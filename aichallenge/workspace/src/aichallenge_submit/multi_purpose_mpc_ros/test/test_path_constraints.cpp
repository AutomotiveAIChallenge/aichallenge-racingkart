#include "path_constraints.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::distance_to_band_wall;
using test::make_band_map;
using test::make_straight_path;
using test::path_y;
using test::straight_path_size;
using test::waypoint_x;

// Inputs shared by the tests: the bounds are computed for waypoint 4 (x = 5.0) of the straight
// path in the band map, seen from the vehicle two waypoints behind it (x = 4.0).
constexpr int target_wp_id = 4;
const Pose2d vehicle_pose{waypoint_x(target_wp_id - 2), path_y, 0.0};
constexpr double model_width = 1.0;  // minimum width of a free segment
constexpr double margin = 0.5;
constexpr double bound_without_obstacle = distance_to_band_wall - margin;  // 1.6

// Obstacle of radius 0.5 m below the path at x = 5.0: the cells y = 10.0 .. 9.1 m are occupied on
// the column of the target waypoint, which leaves an upper free segment 12.1 -> 10.0 m (2.1 m)
// and a lower one 9.1 -> 7.9 m (1.2 m).
const Obstacle obstacle_below_path{waypoint_x(target_wp_id), 9.5, 0.5};
// Obstacle of radius 2.5 m that covers the whole band at x = 5.0.
const Obstacle obstacle_blocking_band{waypoint_x(target_wp_id), path_y, 2.5};

struct Fixture
{
  OccupancyGridMap static_map = make_band_map();
  ReferencePath path = *make_straight_path(static_map);
  OccupancyGridMap map = static_map;  // the map on which the obstacles are drawn
};

TEST(PathConstraints, WithoutObstacleBoundsAreStaticWidthMinusMargin)
{
  Fixture f;
  const int horizon = 3;
  const double expected_ub = bound_without_obstacle;
  const double expected_lb = -bound_without_obstacle;

  const PathConstraintsResult actual = update_path_constraints(
    f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);

  ASSERT_EQ(actual.bounds.ub.size(), static_cast<std::size_t>(horizon));
  for (int n = 0; n < horizon; ++n) {
    EXPECT_NEAR(actual.bounds.ub[static_cast<std::size_t>(n)], expected_ub, 1e-9);
    EXPECT_NEAR(actual.bounds.lb[static_cast<std::size_t>(n)], expected_lb, 1e-9);
  }
  EXPECT_TRUE(actual.log_messages.empty());
}

TEST(PathConstraints, ObstacleOnPathSelectsWiderFreeSegment)
{
  // The upper segment is selected. Its lower end is on the path (lb = 0), so lb = 0 + margin.
  Fixture f;
  f.map.add_obstacles({obstacle_below_path});
  const int horizon = 1;
  const double expected_ub = bound_without_obstacle;
  const double expected_lb = 0.0 + margin;

  const PathConstraintsResult actual = update_path_constraints(
    f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);

  EXPECT_NEAR(actual.bounds.ub[0], expected_ub, 1e-9);
  EXPECT_NEAR(actual.bounds.lb[0], expected_lb, 1e-9);
}

TEST(PathConstraints, WithoutFreeSegmentReturnsLogMessageAndFallsBackToStaticBounds)
{
  // No free segment: the waypoint itself is used, which is narrower than 2 * margin, so the
  // static bounds are used.
  Fixture f;
  f.map.add_obstacles({obstacle_blocking_band});
  const int horizon = 1;
  const double expected_ub = bound_without_obstacle;
  const double expected_lb = -bound_without_obstacle;
  const std::size_t expected_log_messages = 1;

  const PathConstraintsResult actual = update_path_constraints(
    f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);

  EXPECT_NEAR(actual.bounds.ub[0], expected_ub, 1e-9);
  EXPECT_NEAR(actual.bounds.lb[0], expected_lb, 1e-9);
  ASSERT_EQ(actual.log_messages.size(), expected_log_messages);
  EXPECT_EQ(actual.log_messages[0].kind, LogMessageKind::NoFreeSegment);
}

TEST(PathConstraints, BoundsWidenAgainAfterObstacleDisappears)
{
  // Each call depends only on the map: after the obstacle is removed, the next call uses the
  // bound without the obstacle again.
  Fixture f;
  const int horizon = 1;
  f.map.add_obstacles({obstacle_below_path});
  update_path_constraints(f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);
  f.map.reset();
  const double expected_lb = -bound_without_obstacle;

  const PathConstraintsResult actual = update_path_constraints(
    f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);

  EXPECT_NEAR(actual.bounds.lb[0], expected_lb, 1e-9);
}

TEST(PathConstraints, SimplePathConstraintsSubtractSafetyMargin)
{
  // 2.1 m - 1.0 m on each side.
  auto path = make_straight_path(make_band_map());
  ASSERT_TRUE(path.has_value());
  const int horizon = 3;
  const double margin = 1.0;
  const double expected_ub = 1.1;
  const double expected_lb = -1.1;

  const std::vector<PathBounds> table = create_simple_path_constraints(*path, horizon, margin);

  ASSERT_EQ(static_cast<int>(table.size()), straight_path_size - 1);
  const PathBounds & first_row = table[0];
  ASSERT_EQ(first_row.ub.size(), static_cast<std::size_t>(horizon));
  EXPECT_NEAR(first_row.ub[0], expected_ub, 1e-9);
  EXPECT_NEAR(first_row.lb[0], expected_lb, 1e-9);
}

TEST(PathConstraints, SimplePathConstraintsAreZeroWhenMarginIsWiderThanPath)
{
  // 2.1 - 3.0 < -2.1 + 3.0 -> both 0.
  auto path = make_straight_path(make_band_map());
  ASSERT_TRUE(path.has_value());
  const int horizon = 3;
  const double margin_wider_than_path = 3.0;

  const std::vector<PathBounds> table =
    create_simple_path_constraints(*path, horizon, margin_wider_than_path);

  const PathBounds & first_row = table[0];
  EXPECT_DOUBLE_EQ(first_row.ub[0], 0.0);
  EXPECT_DOUBLE_EQ(first_row.lb[0], 0.0);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
