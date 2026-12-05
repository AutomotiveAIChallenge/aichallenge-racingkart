#include "path_constraints.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::distance_to_band_wall;
using test::large_map_cells;
using test::make_band_map;
using test::make_map;
using test::make_straight_path;
using test::make_straight_path_params;
using test::path_end_x;
using test::path_start_x;
using test::path_y;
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

// Smoothing of the border cells. It needs a path that is not parallel to the axes: on the
// straight path above, the line from a waypoint to its border cell is vertical, and
// calculate_intersection() gives up on vertical lines. The tilted path goes up by 1 m per 10 m.
constexpr double tilt = 0.1;
const double tilt_norm = std::sqrt(1.0 + tilt * tilt);

// Signed distance from the tilted path (positive on the left) and distance along it.
double distance_from_tilted_path(const double x, const double y)
{
  return ((y - path_y) - tilt * (x - path_start_x)) / tilt_norm;
}
double distance_along_tilted_path(const double x, const double y)
{
  return ((x - path_start_x) + tilt * (y - path_y)) / tilt_norm;
}

// Band of 2.0 m on each side of the tilted path. With notch_along, the right wall has a notch of
// 0.5 m in depth and 0.5 m in length around that distance along the path.
OccupancyGridMap make_tilted_band_map(const std::optional<double> notch_along = std::nullopt)
{
  return make_map(large_map_cells, large_map_cells, [notch_along](double x, double y) {
    const double d = distance_from_tilted_path(x, y);
    const bool in_notch = notch_along &&
                          std::abs(distance_along_tilted_path(x, y) - *notch_along) < 0.25 &&
                          d >= -2.55 && d < 0.0;
    return std::abs(d) <= 2.05 || in_notch;
  });
}

std::optional<ReferencePath> make_tilted_path(const OccupancyGridMap & map)
{
  const double end_y = path_y + tilt * (path_end_x - path_start_x);
  return ReferencePath::create(
    map, {path_start_x, path_end_x}, {path_y, end_y}, {1.0, 1.0}, make_straight_path_params());
}

// The border cells of a step are smoothed with its neighbors when 3 steps before it and 2 steps
// after it are in the horizon: a horizon of 7 starting 3 waypoints before (3 steps on each side)
// smooths the step of the waypoint.
constexpr int smoothing_horizon = 7;
constexpr int smoothed_step = 3;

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

  const PathBoundsResult actual =
    obstacle_path_bounds(f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);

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

  const PathBoundsResult actual =
    obstacle_path_bounds(f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);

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

  const PathBoundsResult actual =
    obstacle_path_bounds(f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);

  EXPECT_NEAR(actual.bounds.ub[0], expected_ub, 1e-9);
  EXPECT_NEAR(actual.bounds.lb[0], expected_lb, 1e-9);
  ASSERT_EQ(actual.log_messages.size(), expected_log_messages);
  EXPECT_EQ(actual.log_messages[0].kind, LogMessageKind::NoFreeSegment);
}

TEST(PathConstraints, MarginWiderThanPathReturnsLogMessageAndZeroBounds)
{
  // 2.1 - 3.0 < -2.1 + 3.0: the bounds cross, so both are 0 and the path is reported.
  Fixture f;
  const int horizon = 1;
  const double margin_wider_than_path = 3.0;

  const PathBoundsResult actual = obstacle_path_bounds(
    f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin_wider_than_path);

  EXPECT_DOUBLE_EQ(actual.bounds.ub[0], 0.0);
  EXPECT_DOUBLE_EQ(actual.bounds.lb[0], 0.0);
  ASSERT_EQ(actual.log_messages.size(), 1U);
  EXPECT_EQ(actual.log_messages[0].kind, LogMessageKind::InfeasiblePath);
}

TEST(PathConstraints, BoundsWidenAgainAfterObstacleDisappears)
{
  // Each call depends only on the map: after the obstacle is removed, the next call uses the
  // bound without the obstacle again.
  Fixture f;
  const int horizon = 1;
  f.map.add_obstacles({obstacle_below_path});
  obstacle_path_bounds(f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);
  f.map.reset();
  const double expected_lb = -bound_without_obstacle;

  const PathBoundsResult actual =
    obstacle_path_bounds(f.path, f.map, target_wp_id, vehicle_pose, horizon, model_width, margin);

  EXPECT_NEAR(actual.bounds.lb[0], expected_lb, 1e-9);
}

TEST(PathConstraints, NotchInWallIsSmoothedToBoundOfNeighbors)
{
  // Alone, the waypoint at the notch has a lower bound about 0.5 m further out than its
  // neighbors. In a horizon with 3 steps on each side, its border cell is moved onto the line
  // between the border cells of its neighbors, which is on the safer side and free.
  const ReferencePath plain_path = *make_tilted_path(make_tilted_band_map());
  const Waypoint & wp = plain_path.get_waypoint(target_wp_id);
  const OccupancyGridMap map = make_tilted_band_map(distance_along_tilted_path(wp.x, wp.y));
  const ReferencePath path = *make_tilted_path(map);
  const int start_wp_id = target_wp_id - smoothed_step;

  const PathBoundsResult alone =
    obstacle_path_bounds(path, map, target_wp_id, vehicle_pose, 1, model_width, margin);
  const PathBoundsResult actual = obstacle_path_bounds(
    path, map, start_wp_id, vehicle_pose, smoothing_horizon, model_width, margin);

  ASSERT_EQ(actual.bounds.lb.size(), static_cast<std::size_t>(smoothing_horizon));
  const double neighbor_lb = actual.bounds.lb[smoothed_step - 1];
  EXPECT_LT(alone.bounds.lb[0], neighbor_lb - 0.4);
  EXPECT_NEAR(actual.bounds.lb[smoothed_step], neighbor_lb, 1e-6);
}

TEST(PathConstraints, SmoothingDoesNotWidenBoundsAroundObstacle)
{
  // An obstacle 0.5 m to the right of the waypoint raises its lower bound to 0.5 m. Smoothing
  // would move it onto the line between its neighbors, which is wider, so it is kept.
  const OccupancyGridMap static_map = make_tilted_band_map();
  const ReferencePath path = *make_tilted_path(static_map);
  const Waypoint & wp = path.get_waypoint(target_wp_id);
  const Point2d right_normal{tilt / tilt_norm, -1.0 / tilt_norm};
  OccupancyGridMap map = static_map;
  map.add_obstacles({Obstacle{wp.x + 0.5 * right_normal.x, wp.y + 0.5 * right_normal.y, 0.5}});
  const int start_wp_id = target_wp_id - smoothed_step;
  const double expected_lb = 0.0 + margin;

  const PathBoundsResult alone =
    obstacle_path_bounds(path, map, target_wp_id, vehicle_pose, 1, model_width, margin);
  const PathBoundsResult actual = obstacle_path_bounds(
    path, map, start_wp_id, vehicle_pose, smoothing_horizon, model_width, margin);

  EXPECT_NEAR(alone.bounds.lb[0], expected_lb, 1e-9);
  ASSERT_EQ(actual.bounds.lb.size(), static_cast<std::size_t>(smoothing_horizon));
  EXPECT_NEAR(actual.bounds.lb[smoothed_step], expected_lb, 1e-9);
}

TEST(PathConstraints, SafetyMarginIsWidthDividedBySqrtTwo)
{
  const double vehicle_width = 2.0;
  const double expected = 1.4142135623730951;  // 2 / sqrt(2)

  const double actual = safety_margin(vehicle_width);

  EXPECT_NEAR(actual, expected, 1e-15);
}

TEST(PathConstraints, SimplePathBoundsSubtractSafetyMargin)
{
  // 2.1 m - 1.0 m on each side.
  auto path = make_straight_path(make_band_map());
  ASSERT_TRUE(path.has_value());
  const int horizon = 3;
  const double margin = 1.0;
  const double expected_ub = 1.1;
  const double expected_lb = -1.1;

  const PathBounds actual = simple_path_bounds(*path, 0, horizon, margin);

  ASSERT_EQ(actual.ub.size(), static_cast<std::size_t>(horizon));
  EXPECT_NEAR(actual.ub[0], expected_ub, 1e-9);
  EXPECT_NEAR(actual.lb[0], expected_lb, 1e-9);
}

TEST(PathConstraints, SimplePathBoundsAreZeroWhenMarginIsWiderThanPath)
{
  // 2.1 - 3.0 < -2.1 + 3.0 -> both 0.
  auto path = make_straight_path(make_band_map());
  ASSERT_TRUE(path.has_value());
  const int horizon = 3;
  const double margin_wider_than_path = 3.0;

  const PathBounds actual = simple_path_bounds(*path, 0, horizon, margin_wider_than_path);

  EXPECT_DOUBLE_EQ(actual.ub[0], 0.0);
  EXPECT_DOUBLE_EQ(actual.lb[0], 0.0);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
