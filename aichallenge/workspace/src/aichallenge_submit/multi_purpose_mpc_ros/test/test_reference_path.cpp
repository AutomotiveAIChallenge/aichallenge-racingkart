#include "reference_path.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::distance_to_band_wall;
using test::make_band_map;
using test::make_open_map;
using test::make_straight_path;
using test::make_straight_path_params;
using test::straight_path_size;

// Waypoint 5 is at x = 5.5, far enough from both ends of the straight path.
constexpr int middle_waypoint = 5;

// 72 points on a circle of radius 5 m around (10, 10).
constexpr double circle_radius = 5.0;
std::optional<ReferencePath> make_circle_path(const OccupancyGridMap & map)
{
  constexpr int n_points = 72;
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> v;
  for (int i = 0; i < n_points; ++i) {
    const double theta = 2.0 * pi * i / n_points;
    x.push_back(10.0 + circle_radius * std::cos(theta));
    y.push_back(10.0 + circle_radius * std::sin(theta));
    v.push_back(1.0);
  }
  ReferencePathParams params = make_straight_path_params();
  params.resolution = 0.6;
  params.circular = true;
  return ReferencePath::create(map, x, y, v, params);
}

TEST(ReferencePath, StraightPathHasEvenlySpacedWaypointsWithZeroCurvature)
{
  // 12 m resampled every 0.5 m (25 points), smoothed with 5 points (21 points), and the last point
  // only gives the direction: 20 waypoints at x = 3.0, ..., 12.5.
  const OccupancyGridMap map = make_open_map();
  const int expected_size = straight_path_size;
  const double expected_first_x = 3.0;
  const double expected_last_x = 12.5;

  const auto path = make_straight_path(map);

  ASSERT_TRUE(path.has_value());
  ASSERT_EQ(path->size(), expected_size);
  EXPECT_DOUBLE_EQ(path->waypoints().front().x, expected_first_x);
  EXPECT_DOUBLE_EQ(path->waypoints().back().x, expected_last_x);
  for (const auto & wp : path->waypoints()) {
    EXPECT_DOUBLE_EQ(wp.psi, 0.0);
    EXPECT_DOUBLE_EQ(wp.kappa, 0.0);
  }
}

TEST(ReferencePath, SegmentLengthsAreDistancesBetweenWaypoints)
{
  const OccupancyGridMap map = make_open_map();
  const double expected_first_segment = 0.0;
  const double expected_other_segments = 0.5;
  const double expected_length_to_waypoint_4 = 2.0;

  const auto path = make_straight_path(map);

  ASSERT_TRUE(path.has_value());
  EXPECT_DOUBLE_EQ(path->segment_lengths().front(), expected_first_segment);
  EXPECT_DOUBLE_EQ(path->segment_lengths().back(), expected_other_segments);
  EXPECT_DOUBLE_EQ(path->cumulative_lengths()[4], expected_length_to_waypoint_4);
}

TEST(ReferencePath, CircleHasCurvatureOfInverseRadius)
{
  // The points are 0.44 m apart (no resampling) and the 5-point moving average shrinks the radius
  // by (1 + 2 cos(d) + 2 cos(2d)) / 5 = 0.992 (d = 2 pi / 72), i.e. kappa = 0.2015.
  const OccupancyGridMap map = make_open_map();
  const double expected_kappa = 1.0 / circle_radius;

  const auto path = make_circle_path(map);

  ASSERT_TRUE(path.has_value());
  // The first waypoint always has zero curvature (no previous point).
  for (int i = 1; i < path->size(); ++i) {
    EXPECT_NEAR(path->get_waypoint(i).kappa, expected_kappa, 0.003) << "waypoint " << i;
  }
}

TEST(ReferencePath, WidthIsDistanceToNearestOccupiedCellOnEachSide)
{
  const OccupancyGridMap map = make_band_map();
  const double expected_ub = distance_to_band_wall;
  const double expected_lb = -distance_to_band_wall;
  const double expected_left_border_y = 12.1;
  const double expected_right_border_y = 7.9;

  const auto path = make_straight_path(map);

  ASSERT_TRUE(path.has_value());
  const Waypoint & wp = path->get_waypoint(middle_waypoint);
  EXPECT_NEAR(wp.ub, expected_ub, 1e-9);
  EXPECT_NEAR(wp.lb, expected_lb, 1e-9);
  EXPECT_NEAR(wp.left_border_cell.y, expected_left_border_y, 1e-9);
  EXPECT_NEAR(wp.right_border_cell.y, expected_right_border_y, 1e-9);
}

TEST(ReferencePath, WidthIsMaxWidthInOpenMap)
{
  // Without obstacles the width is the distance to the farthest free cell (max_width).
  const OccupancyGridMap map = make_open_map();
  const double expected_ub = make_straight_path_params().max_width;

  const auto path = make_straight_path(map);

  ASSERT_TRUE(path.has_value());
  EXPECT_NEAR(path->get_waypoint(middle_waypoint).ub, expected_ub, 1e-9);
}

TEST(ReferencePath, VelocityOfNearestTrajectoryPointIsAssigned)
{
  // The first waypoint is nearest to the start point and the last one to the end point.
  const OccupancyGridMap map = make_open_map();
  const double start_velocity = 1.0;
  const double end_velocity = 3.0;

  const auto path = make_straight_path(map, start_velocity, end_velocity);

  ASSERT_TRUE(path.has_value());
  EXPECT_DOUBLE_EQ(path->waypoints().front().v_ref, start_velocity);
  EXPECT_DOUBLE_EQ(path->waypoints().back().v_ref, end_velocity);
}

TEST(ReferencePath, TooShortTrajectoryIsRejected)
{
  // 0.4 m (< resolution 0.5 m): no point survives the smoothing.
  const OccupancyGridMap map = make_open_map();
  const std::vector<double> x{2.0, 2.4};
  const std::vector<double> y{10.0, 10.0};
  const std::vector<double> v{1.0, 1.0};

  const auto path = ReferencePath::create(map, x, y, v, make_straight_path_params());

  EXPECT_FALSE(path.has_value());
}

TEST(ReferencePath, EmptyTrajectoryIsRejected)
{
  const OccupancyGridMap map = make_open_map();
  const std::vector<double> empty;

  const auto path = ReferencePath::create(map, empty, empty, empty, make_straight_path_params());

  EXPECT_FALSE(path.has_value());
}

TEST(ReferencePath, GetWaypointWrapsAroundOnCircularPath)
{
  const auto path = make_circle_path(make_open_map());
  ASSERT_TRUE(path.has_value());
  const int one_lap_plus_one = path->size() + 1;

  const Waypoint & actual = path->get_waypoint(one_lap_plus_one);

  EXPECT_EQ(&actual, &path->waypoints()[1]);
}

TEST(ReferencePath, GetWaypointStopsAtLastWaypointOnOpenPath)
{
  const auto path = make_straight_path(make_open_map());
  ASSERT_TRUE(path.has_value());
  const int beyond_end = path->size() + 5;

  const Waypoint & actual = path->get_waypoint(beyond_end);

  EXPECT_EQ(&actual, &path->waypoints().back());
}

TEST(ReferencePath, GetWaypointCountsNegativeIdFromEnd)
{
  const auto path = make_straight_path(make_open_map());
  ASSERT_TRUE(path.has_value());
  const int last_from_end = -1;

  const Waypoint & actual = path->get_waypoint(last_from_end);

  EXPECT_EQ(&actual, &path->waypoints().back());
}

TEST(ReferencePath, SimplePathConstraintsSubtractSafetyMargin)
{
  // 2.1 m - 1.0 m on each side.
  auto path = make_straight_path(make_band_map());
  ASSERT_TRUE(path.has_value());
  const int horizon = 3;
  const double margin = 1.0;
  const double expected_ub = 1.1;
  const double expected_lb = -1.1;

  path->update_simple_path_constraints(horizon, margin);

  ASSERT_EQ(path->simple_path_constraints_rows(), straight_path_size - 1);
  const PathBounds & first_row = path->simple_path_constraints(0);
  ASSERT_EQ(first_row.ub.size(), static_cast<std::size_t>(horizon));
  EXPECT_NEAR(first_row.ub[0], expected_ub, 1e-9);
  EXPECT_NEAR(first_row.lb[0], expected_lb, 1e-9);
}

TEST(ReferencePath, SimplePathConstraintsAreZeroWhenMarginIsWiderThanPath)
{
  // 2.1 - 3.0 < -2.1 + 3.0 -> both 0.
  auto path = make_straight_path(make_band_map());
  ASSERT_TRUE(path.has_value());
  const int horizon = 3;
  const double margin_wider_than_path = 3.0;

  path->update_simple_path_constraints(horizon, margin_wider_than_path);

  const PathBounds & first_row = path->simple_path_constraints(0);
  EXPECT_DOUBLE_EQ(first_row.ub[0], 0.0);
  EXPECT_DOUBLE_EQ(first_row.lb[0], 0.0);
}

TEST(ReferencePath, SetVRefOverwritesAllWaypoints)
{
  auto path = make_straight_path(make_open_map(), 1.0, 3.0);
  ASSERT_TRUE(path.has_value());
  const double new_v_ref = 2.5;

  path->set_v_ref(new_v_ref);

  for (const auto & wp : path->waypoints()) {
    EXPECT_DOUBLE_EQ(wp.v_ref, new_v_ref);
  }
}

TEST(ReferencePath, ResetDynamicConstraintsRestoresStaticBounds)
{
  auto path = make_straight_path(make_band_map());
  ASSERT_TRUE(path.has_value());
  Waypoint & wp = path->get_waypoint(middle_waypoint);
  const double narrowed_bound = 0.1;
  wp.ub_sm = narrowed_bound;
  wp.lb_sm = -narrowed_bound;

  path->reset_dynamic_constraints();

  EXPECT_DOUBLE_EQ(wp.ub_sm, wp.ub);
  EXPECT_DOUBLE_EQ(wp.lb_sm, wp.lb);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
