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
 * @brief The survivor spread: a localisation whose refined survivors fit
 * nearly as well as the winner but stand far from it reports that ambiguity
 * in its covariance.
 * @details
 * **The room.** A bordered rectangle, drawn here, whose grid is symmetric
 * under a half turn about its centre. A sensor off the centre and the same
 * sensor mirrored through the centre and turned half a turn see the same
 * thing, so the room has two equally good answers 1.34 metres and half a turn
 * apart. The same room with a pillar off both of its axes of symmetry has one.
 * **The hypotheses.** Handed in, one at each of the two answers, at one
 * orientation each, so that both survive the sift and both are refined. The
 * unambiguous run of each room is handed the first answer alone, and its
 * covariance is the winner's curvature with no spread on it.
 * **The spread.** The ambiguous run less the unambiguous run of the same room
 * is the spread alone. It is the sum of the survivors' squared offsets from
 * the winner, each at its normalised weight. The survivor that is not the
 * winner is half a turn away, so the heading gains its weight times pi
 * squared, and x and y gain its weight times the products of its own
 * offsets. That weight would be a half if both answers fitted equally well.
 * They differ slightly after refinement, so it is worked out here from the
 * error each of them is left with.
 * **Two metrics that disagree.** The room with the pillar, and a scan that is
 * the first answer's on most of the rays on which the two answers differ and the
 * mirrored answer's on the few on which they differ most. `truncated_squares`
 * counts rays and takes the first answer. `caer` adds metres up and takes the
 * mirrored one. The covariance stands about the first answer then, and the
 * weights still come from `caer`.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <memory>
#include <numeric>
#include <vector>

#include <Eigen/Core>

#include "cbgl/cbgl.hpp"
#include "fsm_localisation/fsm_localisation.hpp"
#include "fsm_localisation/occupancy_grid_map.hpp"

namespace
{
using cbgl::Error;
using cbgl::FreeSpace;
using cbgl::Localiser;
using cbgl::Metric;
using cbgl::Parameters;
using cbgl::Point;
using cbgl::Pose;
using cbgl::Result;
using fsm_localisation::CastingMethod;
using fsm_localisation::CellCoordinates;
using fsm_localisation::Corrector;
using fsm_localisation::OccupancyGridMap;
using fsm_localisation::WorldPoint;

const std::int8_t kBlocked = 100;
const std::int8_t kFree = 0;

const int kOccupancyThreshold = 50;

/**
 * @brief The grid: 64 by 48 cells of 5 cm, so that its centre lies on the
 * corner of four cells and the grid is its own half turn about it.
 */
const unsigned int kColumns = 64U;
const unsigned int kRows = 48U;
const double kResolution = 0.05;

const unsigned int kPillarFirstColumn = 44U;
const unsigned int kPillarLastColumn = 47U;
const unsigned int kPillarFirstRow = 20U;
const unsigned int kPillarLastRow = 23U;

/**
 * @brief Where the first answer stands from the room's centre, in metres,
 * and which way it faces, in radians.
 */
const double kAnswerOffsetX = 0.60;
const double kAnswerOffsetY = 0.30;
const double kAnswerHeading = 0.3;

const unsigned int kRayCount = 360U;

/**
 * @brief Twice the grid's own diagonal, in metres, so that no ray inside the
 * room reports the maximum range.
 */
const double kRangeMax =
  2.0 * std::hypot(kColumns * kResolution, kRows * kResolution);

const double kFullTurn = 2.0 * M_PI;

const unsigned int kOneOrientation = 1U;
const unsigned int kTopK = 2U;

const unsigned int kSeed = 20260818U;

/**
 * @brief The scale of the estimate, at which the weights below are worked out.
 */
const double kUnscaled = 1.0;

/**
 * @brief The matcher's settings, as the package's other localiser cases
 * take them. The bounds are in metres and radians.
 */
const unsigned int kIterations = 3U;
const double kXyBound = 1.2;
const double kTBound = 0.786;
const unsigned int kMaxRecoveries = 10U;

/**
 * @brief How far a gain may stand from the expected gain, as a share of the
 * expected gain.
 */
const double kGainRelativeTolerance = 0.01;

/**
 * @brief The share of the metres between the two answers' scans that the scan
 * of the disagreeing metrics takes from the mirrored answer.
 */
const double kMirroredShare = 0.55;

const Eigen::Index kHeading = 2;
const Eigen::Index kPositionAxes = 2;

nav_msgs::msg::OccupancyGrid gridMessage(const bool with_pillar)
{
  nav_msgs::msg::OccupancyGrid message;

  message.info.width = kColumns;
  message.info.height = kRows;
  message.info.resolution = static_cast<float>(kResolution);
  message.info.origin.orientation.w = 1.0;

  message.data.assign(static_cast<std::size_t>(kColumns) * kRows, kFree);

  const auto block =
    [&message](const unsigned int column, const unsigned int row)
    {
      message.data[static_cast<std::size_t>(row) * kColumns + column] =
        kBlocked;
    };

  for (unsigned int column = 0U; column < kColumns; column++)
  {
    block(column, 0U);
    block(column, kRows - 1U);
  }

  for (unsigned int row = 0U; row < kRows; row++)
  {
    block(0U, row);
    block(kColumns - 1U, row);
  }

  if (with_pillar)
    for (unsigned int column = kPillarFirstColumn;
         column <= kPillarLastColumn; column++)
      for (unsigned int row = kPillarFirstRow; row <= kPillarLastRow; row++)
        block(column, row);

  return message;
}

std::shared_ptr<const OccupancyGridMap> mapOfTheRoom(const bool with_pillar)
{
  const auto built = OccupancyGridMap::build(
    gridMessage(with_pillar), kOccupancyThreshold,
    CastingMethod::ray_marching);

  return built.has_value() ? built.value() : nullptr;
}

FreeSpace freeSpaceOfTheRoom(const OccupancyGridMap& map)
{
  FreeSpace free_space;
  free_space.resolution = map.resolution();

  for (unsigned int column = 0U; column < map.width(); column++)
    for (unsigned int row = 0U; row < map.height(); row++)
    {
      const WorldPoint point = map.worldFromCell(CellCoordinates{
        .column = column + 0.5, .row = row + 0.5});

      if (map.isFree(point.x, point.y))
        free_space.cells.push_back(Point{.x = point.x, .y = point.y});
    }

  return free_space;
}

/**
 * @brief The room's centre, about which the bare room is its own half turn.
 */
Point centreOf(const OccupancyGridMap& map)
{
  const WorldPoint point = map.worldFromCell(CellCoordinates{
    .column = kColumns / 2.0, .row = kRows / 2.0});

  return Point{.x = point.x, .y = point.y};
}

Pose firstAnswerIn(const OccupancyGridMap& map)
{
  const Point centre = centreOf(map);

  return Pose{
    .x = centre.x + kAnswerOffsetX,
    .y = centre.y + kAnswerOffsetY,
    .t = kAnswerHeading};
}

/**
 * @brief The first answer turned half a turn about the room's centre.
 */
Pose mirroredAnswerIn(const OccupancyGridMap& map)
{
  const Point centre = centreOf(map);

  return Pose{
    .x = centre.x - kAnswerOffsetX,
    .y = centre.y - kAnswerOffsetY,
    .t = FSM::Utils::wrapAngle(kAnswerHeading + M_PI)};
}

/**
 * @brief The settings every run here takes, the estimate of the covariance
 * switched on.
 * @remark The one place that names how the matcher is asked for an estimate.
 */
Parameters estimatingParameters()
{
  Parameters parameters;
  parameters.da = kOneOrientation;
  parameters.top_k_caers = kTopK;
  parameters.rng_seed = kSeed;

  parameters.matcher.size_scan = kRayCount;
  parameters.matcher.rng_seed = kSeed;
  parameters.matcher.num_iterations = kIterations;
  parameters.matcher.xy_bound = kXyBound;
  parameters.matcher.t_bound = kTBound;
  parameters.matcher.max_recoveries = kMaxRecoveries;
  parameters.matcher.enforce_early_gearup = true;
  parameters.matcher.enforce_translation_bound = true;
  parameters.matcher.recover_on_failed_sift = true;
  parameters.matcher.occupancy_threshold = kOccupancyThreshold;
  parameters.matcher.estimate_map_covariance = true;
  parameters.matcher.map_covariance_scale = kUnscaled;

  return parameters;
}

/**
 * @brief The covariance a run reports over x, y and heading, or not a number
 * in every entry where it reports none.
 * @remark The one place that reads the covariance off a result.
 */
Eigen::Matrix3d covarianceOf(const Result& result)
{
  EXPECT_TRUE(result.covariance.has_value())
    << "a run with the estimate switched on reported no covariance";

  return result.covariance.value_or(
    Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN()));
}

/**
 * @brief The covariances of one room's ambiguous run and of its unambiguous
 * run, whose difference is the survivor spread.
 */
struct RoomRuns
{
  Eigen::Matrix3d ambiguous{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d unambiguous{Eigen::Matrix3d::Zero()};

  Eigen::Matrix3d gain() const
  {
    return ambiguous - unambiguous;
  }
};

RoomRuns runsIn(const bool with_pillar)
{
  const std::shared_ptr<const OccupancyGridMap> map =
    mapOfTheRoom(with_pillar);
  EXPECT_NE(map, nullptr);

  if (map == nullptr)
    return RoomRuns{};

  const Pose first = firstAnswerIn(*map);
  const Pose mirrored = mirroredAnswerIn(*map);

  const std::vector<double> measured =
    map->ranges(first, kRayCount, kRangeMax);

  const Localiser localiser(estimatingParameters(), map,
    freeSpaceOfTheRoom(*map));

  const std::vector<Pose> both{first, mirrored};
  const std::vector<Pose> alone{first};

  const std::expected<Result, Error> ambiguous =
    localiser.localise(measured, kRangeMax, both, kFullTurn, -M_PI);
  const std::expected<Result, Error> unambiguous =
    localiser.localise(measured, kRangeMax, alone, kFullTurn, -M_PI);

  EXPECT_TRUE(ambiguous.has_value());
  EXPECT_TRUE(unambiguous.has_value());

  if (!ambiguous.has_value() || !unambiguous.has_value())
    return RoomRuns{};

  return RoomRuns{
    .ambiguous = covarianceOf(*ambiguous),
    .unambiguous = covarianceOf(*unambiguous)};
}

/**
 * @brief What one of the two answers of the bare room is left with after its
 * refinement.
 */
struct RefinedAnswer
{
  Pose pose;
  double error{0.0};
  double scale{0.0};
};

RefinedAnswer refinedFrom(const Pose& start,
  const std::vector<double>& measured,
  const std::shared_ptr<const OccupancyGridMap>& map)
{
  const Corrector corrector(estimatingParameters().matcher, map);
  const auto correction =
    corrector.correct(measured, start, kRangeMax, kFullTurn, -M_PI);

  EXPECT_TRUE(correction.has_value());

  if (!correction.has_value())
    return RefinedAnswer{};

  EXPECT_TRUE(correction->covariance.has_value());

  if (!correction->covariance.has_value())
    return RefinedAnswer{};

  return RefinedAnswer{
    .pose = correction->corrected,
    .error = cbgl::caer(measured,
      map->ranges(correction->corrected, kRayCount, kRangeMax), kRangeMax),
    .scale = correction->covariance->scale};
}

/**
 * @brief The bare room's answer that is not the winner: its normalised
 * weight, and its offset from the winner along x and y, in metres.
 */
struct OtherAnswer
{
  double weight{std::numeric_limits<double>::quiet_NaN()};
  Eigen::Vector2d offset{Eigen::Vector2d::Zero()};
};

/**
 * @brief The other answer of the bare room, refined and weighed here.
 * @details The weight is `exp(-(e_other - e_winner) / (scale * rays))`
 * against the winner's weight of one, over the sum of the two, `e` being the
 * summed absolute error of an answer and `scale` the winner's.
 */
OtherAnswer otherAnswer()
{
  const std::shared_ptr<const OccupancyGridMap> map = mapOfTheRoom(false);
  EXPECT_NE(map, nullptr);

  if (map == nullptr)
    return OtherAnswer{};

  const Pose first = firstAnswerIn(*map);
  const std::vector<double> measured =
    map->ranges(first, kRayCount, kRangeMax);

  const RefinedAnswer one = refinedFrom(first, measured, map);
  const RefinedAnswer two = refinedFrom(mirroredAnswerIn(*map), measured, map);
  const double winner_scale = one.error <= two.error ? one.scale : two.scale;

  const double weight = std::exp(
    -std::abs(one.error - two.error) / (winner_scale * kRayCount));

  return OtherAnswer{
    .weight = weight / (1.0 + weight),
    .offset = Eigen::Vector2d(two.pose.x - one.pose.x,
      two.pose.y - one.pose.y)};
}

/**
 * @brief The first answer's scan, with the mirrored answer's range on the rays
 * where the two differ most, until those rays hold `kMirroredShare` of all the
 * metres between the two scans.
 */
std::vector<double> scanTheMetricsDisagreeOn(const OccupancyGridMap& map)
{
  std::vector<double> measured =
    map.ranges(firstAnswerIn(map), kRayCount, kRangeMax);
  const std::vector<double> mirrored =
    map.ranges(mirroredAnswerIn(map), kRayCount, kRangeMax);

  std::vector<double> differences(kRayCount);
  for (std::size_t i = 0; i < kRayCount; i++)
    differences[i] = std::abs(measured[i] - mirrored[i]);

  std::vector<std::size_t> order(kRayCount);
  std::iota(order.begin(), order.end(), std::size_t{0});
  std::ranges::stable_sort(order, std::ranges::greater{},
    [&differences](const std::size_t i) { return differences[i]; });

  double missing = kMirroredShare *
    std::accumulate(differences.begin(), differences.end(), 0.0);

  for (const std::size_t i : order)
  {
    if (missing <= 0.0)
      break;

    measured[i] = mirrored[i];
    missing -= differences[i];
  }

  return measured;
}

}

/**
 * @brief Where the two metrics choose different answers, the covariance is
 * taken about the answer of `truncated_squares` and `caer` weighs the other one;
 * that weight is worked out here from the errors of the two answers.
 */
TEST(SurvivorSpread, CaerWeighsTheSurvivorsWhicheverMetricChose)
{
  const std::shared_ptr<const OccupancyGridMap> map = mapOfTheRoom(true);
  ASSERT_NE(map, nullptr);

  const Pose first = firstAnswerIn(*map);
  const Pose mirrored = mirroredAnswerIn(*map);
  const std::vector<double> measured = scanTheMetricsDisagreeOn(*map);

  const RefinedAnswer chosen = refinedFrom(first, measured, map);
  const RefinedAnswer other = refinedFrom(mirrored, measured, map);

  ASSERT_LT(other.error, chosen.error)
    << "caer prefers the first answer too, so this case cannot tell which "
    << "metric chose.";

  Parameters parameters = estimatingParameters();
  parameters.metric = Metric::truncated_squares;
  const Localiser localiser(parameters, map, freeSpaceOfTheRoom(*map));

  const std::vector<Pose> both{first, mirrored};
  const std::vector<Pose> alone{first};
  const std::expected<Result, Error> ambiguous =
    localiser.localise(measured, kRangeMax, both, kFullTurn, -M_PI);
  const std::expected<Result, Error> unambiguous =
    localiser.localise(measured, kRangeMax, alone, kFullTurn, -M_PI);

  ASSERT_TRUE(ambiguous.has_value());
  ASSERT_TRUE(unambiguous.has_value());

  EXPECT_EQ(ambiguous->pose.x, chosen.pose.x);
  EXPECT_EQ(ambiguous->pose.y, chosen.pose.y);
  EXPECT_EQ(ambiguous->pose.t, chosen.pose.t);

  const double chosen_weight = std::exp(
    -(chosen.error - other.error) / (chosen.scale * kRayCount));
  const double turn =
    FSM::Utils::wrapAngle(other.pose.t - chosen.pose.t);
  const double expected_gain = turn * turn / (1.0 + chosen_weight);
  const double gain = covarianceOf(*ambiguous)(kHeading, kHeading) -
    covarianceOf(*unambiguous)(kHeading, kHeading);

  EXPECT_NEAR(gain, expected_gain, kGainRelativeTolerance * expected_gain)
    << "the answer that caer prefers weighs one and the chosen one weighs "
    << chosen_weight << ".";
}

/**
 * @brief A room with two equally good answers far apart gains more heading
 * variance from its survivors than the same room made asymmetric; both rooms
 * are drawn here.
 */
TEST(SurvivorSpread, ASymmetricRoomReportsALargerSpreadThanAnAsymmetricOne)
{
  const double symmetric_gain = runsIn(false).gain()(kHeading, kHeading);
  const double asymmetric_gain = runsIn(true).gain()(kHeading, kHeading);

  EXPECT_GT(symmetric_gain, asymmetric_gain)
    << "the symmetric room's second answer is as good as its first and half "
    << "a turn from it, and gained " << symmetric_gain << " rad^2 of heading "
    << "variance. The room with a pillar has one answer, and gained "
    << asymmetric_gain << " rad^2.";
}

/**
 * @brief An answer half a turn from the winner adds its weight times pi
 * squared to the heading variance; the weight is worked out here from the
 * errors of the two answers.
 */
TEST(SurvivorSpread, AnAnswerHalfATurnAwayAddsItsWeightOfPiSquared)
{
  const RoomRuns symmetric = runsIn(false);

  const double other_weight = otherAnswer().weight;
  const double expected_gain = other_weight * M_PI * M_PI;
  const double gain = symmetric.gain()(kHeading, kHeading);

  EXPECT_NEAR(gain, expected_gain, kGainRelativeTolerance * expected_gain)
    << "the answer that is not the winner weighs " << other_weight
    << " and stands pi from it in heading. The heading variance was "
    << symmetric.unambiguous(kHeading, kHeading)
    << " rad^2 with one answer and "
    << symmetric.ambiguous(kHeading, kHeading) << " rad^2 with both.";
}

/**
 * @brief An answer away from the winner adds its weight times the products
 * of its offsets to the x and y block; the weight and the offsets are worked
 * out here from the two refined answers.
 */
TEST(SurvivorSpread, AnAnswerAwayFromTheWinnerWidensThePosition)
{
  const Eigen::Matrix3d gain = runsIn(false).gain();
  const OtherAnswer other = otherAnswer();

  for (Eigen::Index row = 0; row < kPositionAxes; row++)
    for (Eigen::Index column = 0; column < kPositionAxes; column++)
    {
      const double expected_gain =
        other.weight * other.offset(row) * other.offset(column);

      EXPECT_NEAR(gain(row, column), expected_gain,
        kGainRelativeTolerance * std::abs(expected_gain))
        << "entry " << row << ", " << column << " in square metres";
    }
}
