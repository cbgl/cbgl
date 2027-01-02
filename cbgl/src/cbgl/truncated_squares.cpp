// Copyright 2026 Alexandros Filotheou
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

/**
 * @brief The metric `truncated_squares`: a mean of squared range differences
 * in which no ray counts for more than a limit.
 */
#include "cbgl/truncated_squares.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>

#include <fsm_localisation/fsm_localisation.hpp>

namespace cbgl
{
namespace
{
/** @brief The limit on a range difference, in robust deviations. */
constexpr double kLimitDeviations = 4.0;

/** @brief The deviation of normal noise over its median absolute value. */
constexpr double kMedianToDeviation = 1.4826;

/**
 * @brief Call a function with the measured range and the cast range of each
 * compared ray, in order.
 */
template <typename Visit>
void forEachComparedRay(const std::span<const double> measured,
  const std::span<const double> cast, const Visit& visit)
{
  for (const auto [measured_range, cast_range] :
       std::views::zip(measured, cast))
    if (fsm_localisation::isValidRange(measured_range) &&
        fsm_localisation::isValidRange(cast_range))
      visit(measured_range, cast_range);
}

/**
 * @brief Whether the score of a candidate at its own limit is proven to lie
 * above a bar.
 * @details When more than half of the compared rays differ by more than a
 * distance, so does the median. Each of these rays then adds more than the
 * square of that distance, or of the limit at that distance if the limit is the
 * smaller one. The distance is chosen so that half of the rays already reach
 * the bar. The ray beyond the half outweighs the rounding of the score.
 */
bool isProvenAbove(const double bar, const std::span<const double> measured,
  const std::span<const double> cast)
{
  const double distance =
    std::sqrt(2.0 * bar) / std::min(1.0, truncationLimitOf(1.0));

  std::size_t compared_rays = 0;
  std::size_t rays_beyond = 0;

  forEachComparedRay(measured, cast,
    [&](const double measured_range, const double cast_range)
    {
      compared_rays++;
      rays_beyond += std::abs(measured_range - cast_range) > distance ? 1 : 0;
    });

  return 2 * rays_beyond > compared_rays;
}

/**
 * @brief Move the values that meet a condition to the front, and return how
 * many there are. It has no branch on a value.
 */
template <typename Condition>
std::size_t moveToFront(const std::span<double> values,
  const Condition& condition)
{
  std::size_t count = 0;

  for (double& value : values)
  {
    const double moved = value;
    value = values[count];
    values[count] = moved;
    count += condition(moved) ? 1 : 0;
  }

  return count;
}

/**
 * @brief Reorder the values as `std::nth_element` does, so that the value at a
 * rank is the one that sorting would put there.
 * @details On range differences it takes less time than `std::nth_element`,
 * because the processor has no branch to guess.
 */
void placeRank(std::span<double> values, std::size_t rank)
{
  while (true)
  {
    const double first = values.front();
    const double middle = values[values.size() / 2];
    const double pivot = std::max(std::min(first, middle),
      std::min(std::max(first, middle), values.back()));

    std::size_t split = moveToFront(values,
      [pivot](const double value) { return value < pivot; });

    if (split == 0)
    {
      split = moveToFront(values,
        [pivot](const double value) { return !(value > pivot); });

      if (rank < split)
        return;
    }

    if (rank < split)
    {
      values = values.first(split);
    }
    else
    {
      values = values.subspan(split);
      rank -= split;
    }
  }
}

}

LowestScores::LowestScores(const std::size_t count)
: scores_(count, std::numeric_limits<double>::infinity()),
  highest_(std::numeric_limits<double>::infinity())
{
}

/**
 * @details Most scores are not low enough, and those take no lock. Another
 * thread may add a score before this one has the lock, so the test is made
 * again.
 */
void LowestScores::add(const double score)
{
  if (score >= highest())
    return;

  const std::scoped_lock lock(mutex_);

  if (score >= scores_.front())
    return;

  std::ranges::pop_heap(scores_);
  scores_.back() = score;
  std::ranges::push_heap(scores_);
  highest_.store(scores_.front(), std::memory_order_relaxed);
}

double LowestScores::highest() const noexcept
{
  return highest_.load(std::memory_order_relaxed);
}

bool hasTieAmongLowest(const std::span<const double> scores,
  const std::size_t num_lowest)
{
  std::vector<double> lowest(std::min(num_lowest + 1, scores.size()));
  std::ranges::partial_sort_copy(scores, lowest);

  return std::ranges::adjacent_find(lowest) != lowest.end();
}

/**
 * @details The median of an even count is the mean of the two middle values.
 */
double medianAbsDifference(const std::span<const double> measured,
  const std::span<const double> cast)
{
  std::vector<double> differences;
  differences.reserve(measured.size());

  forEachComparedRay(measured, cast,
    [&differences](const double measured_range, const double cast_range)
    { differences.push_back(std::abs(measured_range - cast_range)); });

  if (differences.empty())
    return std::numeric_limits<double>::infinity();

  const std::size_t middle = differences.size() / 2;
  placeRank(differences, middle);

  if (differences.size() % 2 == 1)
    return differences[middle];

  return 0.5 * (std::ranges::max(std::span(differences).first(middle)) +
    differences[middle]);
}

double truncatedSquares(const std::span<const double> measured,
  const std::span<const double> cast, const double limit)
{
  double sum = 0.0;
  std::size_t compared_rays = 0;

  forEachComparedRay(measured, cast,
    [&](const double measured_range, const double cast_range)
    {
      const double difference =
        std::clamp(measured_range - cast_range, -limit, limit);

      sum += difference * difference;
      compared_rays++;
    });

  return compared_rays > 0 ? sum / static_cast<double>(compared_rays)
    : std::numeric_limits<double>::infinity();
}

/**
 * @details The median takes most of the time of a score, and a candidate that
 * is proven not to be among the lowest does without it.
 */
double truncatedSquaresAmongLowest(const std::span<const double> measured,
  const std::span<const double> cast, LowestScores& lowest)
{
  if (isProvenAbove(lowest.highest(), measured, cast))
    return std::numeric_limits<double>::infinity();

  const double score = truncatedSquares(measured, cast,
    truncationLimitOf(medianAbsDifference(measured, cast)));
  lowest.add(score);

  return score;
}

double truncationLimitOf(const double median) noexcept
{
  return kLimitDeviations * kMedianToDeviation * median;
}

}
