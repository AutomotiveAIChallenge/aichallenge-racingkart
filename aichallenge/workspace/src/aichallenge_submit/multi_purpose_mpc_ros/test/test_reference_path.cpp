#include "reference_path.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::circle_points;
using test::circle_radius;
using test::distance_to_band_wall;
using test::make_band_map;
using test::make_circle_path;
using test::make_open_map;
using test::make_straight_path;
using test::make_straight_path_params;
using test::path_y;
using test::straight_path_size;

// Waypoint 5 is at x = 5.5, far enough from both ends of the straight path.
constexpr int middle_waypoint = 5;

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

TEST(ReferencePath, CircleHasCurvatureOfInverseRadius)
{
  // The points are 0.44 m apart (no resampling) and the 5-point moving average shrinks the radius
  // by (1 + 2 cos(d) + 2 cos(2d)) / 5 = 0.992 (d = 2 pi / 72), i.e. kappa = 0.2015.
  const OccupancyGridMap map = make_open_map();
  const double expected_kappa = 1.0 / circle_radius;

  const auto path = make_circle_path(map);

  ASSERT_TRUE(path.has_value());
  for (int i = 0; i < path->size(); ++i) {
    EXPECT_NEAR(path->get_waypoint(i).kappa, expected_kappa, 0.003) << "waypoint " << i;
  }
}

TEST(ReferencePath, CircularPathHasOneWaypointPerPointWithoutGapAtSeam)
{
  // The last waypoint is followed by the first one at the same distance as the other waypoints.
  const OccupancyGridMap map = make_open_map();

  const auto path = make_circle_path(map);

  ASSERT_TRUE(path.has_value());
  ASSERT_EQ(path->size(), circle_points);
  const Waypoint & first = path->waypoints().front();
  const Waypoint & second = path->get_waypoint(1);
  const Waypoint & last = path->waypoints().back();
  const double expected_step = std::hypot(second.x - first.x, second.y - first.y);
  EXPECT_NEAR(std::hypot(first.x - last.x, first.y - last.y), expected_step, 1e-9);
}

TEST(ReferencePath, CircularPathIgnoresFirstPointRepeatedAtEnd)
{
  // A closed trajectory (the first point again at the end) gives the same waypoints.
  const OccupancyGridMap map = make_open_map();
  const bool close_trajectory = true;

  const auto expected = make_circle_path(map);
  ASSERT_TRUE(expected.has_value());

  const auto path = make_circle_path(map, close_trajectory);

  ASSERT_TRUE(path.has_value());
  ASSERT_EQ(path->size(), expected->size());
  for (int i = 0; i < path->size(); ++i) {
    EXPECT_DOUBLE_EQ(path->get_waypoint(i).x, expected->get_waypoint(i).x) << "waypoint " << i;
    EXPECT_DOUBLE_EQ(path->get_waypoint(i).y, expected->get_waypoint(i).y) << "waypoint " << i;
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

TEST(ReferencePath, ClosestWaypointIsNearestToPosition)
{
  // (5.2, 10.3) is closest to waypoint 4 (x = 5.0).
  const ReferencePath path = *make_straight_path(make_open_map());
  const int expected = 4;

  const int actual = find_closest_waypoint(path, 5.2, path_y + 0.3);

  EXPECT_EQ(actual, expected);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
