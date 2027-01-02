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
 * @brief The metric `truncated_squares` and the shortcut that its sift takes.
 * @details The ranges are written out here, and each expected value is worked
 * out here from the differences that the case names.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <vector>

#include "cbgl/truncated_squares.hpp"

namespace
{
const double kLimitDeviations = 4.0;
const double kMedianToDeviation = 1.4826;
const double kMissing = 0.0;
const double kRange = 5.0;

const unsigned int kSeed = 20260818U;

/**
 * @brief A candidate set of the size a small map gives, and how many survive.
 */
const std::size_t kCandidates = 2000;
const std::size_t kSurvivors = 10;
const std::size_t kRays = 90;

/**
 * @brief The score of a candidate at its own limit, with no shortcut.
 */
double scoreInFull(const std::vector<double>& measured,
  const std::vector<double>& cast)
{
  return cbgl::truncatedSquares(measured, cast,
    cbgl::truncationLimitOf(cbgl::medianAbsDifference(measured, cast)));
}
}

/**
 * @brief A difference beyond the limit counts as that limit, to either side,
 * and a ray missing from the scan does not count.
 */
TEST(TruncatedSquares, ADifferenceBeyondTheLimitCountsAsTheLimit)
{
  const double limit = 0.5;
  const double below = 0.25;
  const double beyond = 2.0;
  const double compared_rays = 3.0;

  const std::vector<double> measured{
    kRange + below, kRange - beyond, kRange + beyond, kMissing};
  const std::vector<double> cast(measured.size(), kRange);

  EXPECT_DOUBLE_EQ(cbgl::truncatedSquares(measured, cast, limit),
    (below * below + 2.0 * limit * limit) / compared_rays);
}

/**
 * @brief A candidate that shares no ray with the scan scores infinity.
 */
TEST(TruncatedSquares, ACandidateWithNoComparedRayScoresInfinity)
{
  const std::vector<double> measured{kRange, kMissing};
  const std::vector<double> cast{kMissing, kRange};

  EXPECT_TRUE(std::isinf(scoreInFull(measured, cast)));
}

/**
 * @brief The limit is four robust deviations, and the median of an even count
 * is the mean of the two middle differences.
 */
TEST(TruncatedSquares, TheLimitFollowsFromTheMedianDifference)
{
  const double lower = 0.125;
  const double upper = 0.25;
  const std::vector<double> measured{
    kRange + upper, kRange - lower, kRange, kRange - 2.0};
  const std::vector<double> cast(measured.size(), kRange);

  const double median = cbgl::medianAbsDifference(measured, cast);

  EXPECT_DOUBLE_EQ(median, 0.5 * (lower + upper));
  EXPECT_DOUBLE_EQ(cbgl::truncationLimitOf(median),
    kLimitDeviations * kMedianToDeviation * median);
}

/**
 * @brief The shortcut leaves the lowest scores as they are, and it leaves some
 * other scores out; the scores without it are worked out here.
 */
TEST(TruncatedSquares, TheShortcutKeepsTheLowestScores)
{
  std::mt19937 generator(kSeed);
  std::uniform_real_distribution<double> spread(0.01, 2.0);
  std::normal_distribution<double> noise;

  const std::vector<double> measured(kRays, kRange);
  cbgl::LowestScores lowest(kSurvivors);

  std::vector<double> in_full;
  std::vector<double> with_shortcut;
  for (std::size_t i = 0; i < kCandidates; i++)
  {
    const double deviation = spread(generator);
    std::vector<double> cast(kRays);
    std::ranges::generate(cast, [&]()
      { return kRange + std::abs(deviation * noise(generator)); });

    in_full.push_back(scoreInFull(measured, cast));
    with_shortcut.push_back(
      cbgl::truncatedSquaresAmongLowest(measured, cast, lowest));
  }

  ASSERT_GT(std::ranges::count(with_shortcut,
      std::numeric_limits<double>::infinity()), 0)
    << "the shortcut left no score out, so this case shows nothing.";

  std::ranges::sort(in_full);
  std::ranges::sort(with_shortcut);

  for (std::size_t i = 0; i < kSurvivors; i++)
    EXPECT_EQ(with_shortcut[i], in_full[i]);
}

/**
 * @brief The shortcut keeps a candidate of which just over half of the rays
 * differ, all by one distance, while the candidate beats the lowest scores so
 * far; the scores without the shortcut are worked out here.
 */
TEST(TruncatedSquares, TheShortcutKeepsACandidateOfWhichHalfTheRaysFit)
{
  const std::size_t differing_rays = kRays / 2 + 1;
  const std::size_t candidates = 2 * kSurvivors;
  const double largest_distance = 1.0;
  const double distance_step = 0.01;

  const std::vector<double> measured(kRays, kRange);
  cbgl::LowestScores lowest(kSurvivors);

  for (std::size_t i = 0; i < candidates; i++)
  {
    std::vector<double> cast(kRays, kRange);
    std::fill_n(cast.begin(), differing_rays,
      kRange + largest_distance - static_cast<double>(i) * distance_step);

    EXPECT_EQ(cbgl::truncatedSquaresAmongLowest(measured, cast, lowest),
      scoreInFull(measured, cast)) << "candidate " << i;
  }
}

/**
 * @brief A tie matters inside the lowest scores and at their edge, and not
 * beyond it.
 */
TEST(TruncatedSquares, ATieIsReportedInsideTheLowestScoresAndAtTheirEdge)
{
  EXPECT_TRUE(cbgl::hasTieAmongLowest(std::vector{3.0, 1.0, 1.0, 2.0}, 3));
  EXPECT_TRUE(cbgl::hasTieAmongLowest(std::vector{3.0, 1.0, 2.0, 2.0}, 2));
  EXPECT_FALSE(cbgl::hasTieAmongLowest(std::vector{3.0, 1.0, 3.0, 2.0}, 2));
}
