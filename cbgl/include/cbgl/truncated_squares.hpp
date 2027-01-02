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

#ifndef CBGL__TRUNCATED_SQUARES_HPP_
#define CBGL__TRUNCATED_SQUARES_HPP_

#include <atomic>
#include <cstddef>
#include <mutex>
#include <span>
#include <vector>

namespace cbgl
{
/**
 * @brief The lowest scores among those that were added. Threads may share one.
 */
class LowestScores
{
public:
  /**
   * @param count how many scores to keep, which is 1 or more.
   */
  explicit LowestScores(std::size_t count);

  /** @brief Keep a score if it is lower than one of the kept scores. */
  void add(double score);

  /**
   * @brief The highest of the kept scores, or infinity while there are fewer
   * than `count`. It never rises, so a score above it is not among the lowest
   * `count` of all scores.
   */
  double highest() const noexcept;

private:
  std::mutex mutex_;

  /** @brief The kept scores, as a heap with the highest one in front. */
  std::vector<double> scores_;

  std::atomic<double> highest_;
};

/**
 * @brief Whether two of the lowest scores are equal, or the last of them equals
 * the score after it.
 * @param num_lowest how many scores count as the lowest.
 */
bool hasTieAmongLowest(std::span<const double> scores, std::size_t num_lowest);

/**
 * @brief The median of the absolute range differences of the compared rays. A
 * ray is compared when its measured range and its cast range are both valid.
 * @return the median in metres, or infinity where no ray is compared.
 */
double medianAbsDifference(std::span<const double> measured,
  std::span<const double> cast);

/**
 * @brief The mean square of the range differences of the compared rays, each
 * difference cut at a limit.
 * @param limit the largest absolute range difference that counts in full, in
 * metres. A larger one counts as this limit.
 * @return the mean in square metres, or infinity where no ray is compared.
 */
double truncatedSquares(std::span<const double> measured,
  std::span<const double> cast, double limit);

/**
 * @brief The same mean at the limit that the candidate's own median gives, for
 * a caller that only wants the lowest scores.
 * @param lowest the lowest scores so far. Every score worked out here is added
 * to them.
 * @return the mean in square metres, or infinity where no ray is compared or
 * where the mean is proven to lie above every score in `lowest`.
 */
double truncatedSquaresAmongLowest(std::span<const double> measured,
  std::span<const double> cast, LowestScores& lowest);

/**
 * @brief The limit on a range difference, in metres, for a median absolute
 * range difference in metres.
 */
double truncationLimitOf(double median) noexcept;

}

#endif
