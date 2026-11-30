#include "spatial_bicycle_model.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::make_open_map;
using test::make_straight_path;
using test::path_y;

Waypoint make_waypoint(const double x, const double y, const double psi)
{
  Waypoint wp;
  wp.x = x;
  wp.y = y;
  wp.psi = psi;
  return wp;
}

// Waypoints of a path heading east and a path heading north, both at the origin.
const Waypoint waypoint_heading_east = make_waypoint(0.0, 0.0, 0.0);
const Waypoint waypoint_heading_north = make_waypoint(0.0, 0.0, pi / 2);

// Reference values for the linearization.
constexpr double v_ref = 2.0;
constexpr double kappa_ref = 0.5;
constexpr double delta_s = 0.6;

TEST(SpatialBicycleModel, LateralDeviationIsPositiveOnLeftOfPath)
{
  // 0.5 m north (left) of a path heading east, heading 0.2 rad to the left.
  const Pose2d pose_left_of_path{1.0, 0.5, 0.2};
  const SpatialState expected{0.5, 0.2, 0.0};

  const SpatialState actual = to_spatial_state(waypoint_heading_east, pose_left_of_path);

  EXPECT_DOUBLE_EQ(actual.e_y, expected.e_y);
  // e_psi goes through the angle normalization (mod), which rounds the last digits.
  EXPECT_NEAR(actual.e_psi, expected.e_psi, 1e-12);
  EXPECT_DOUBLE_EQ(actual.t, expected.t);
}

TEST(SpatialBicycleModel, LateralDeviationFollowsPathHeading)
{
  // 0.3 m west (left) of a path heading north: e_y = -sin(pi / 2) * (-0.3).
  const Pose2d pose_left_of_path{-0.3, 1.0, pi / 2};
  const double expected_e_y = 0.3;
  const double expected_e_psi = 0.0;

  const SpatialState actual = to_spatial_state(waypoint_heading_north, pose_left_of_path);

  EXPECT_NEAR(actual.e_y, expected_e_y, 1e-12);
  EXPECT_NEAR(actual.e_psi, expected_e_psi, 1e-12);
}

TEST(SpatialBicycleModel, HeadingDeviationIsWrappedToPi)
{
  // 3.0 - (-3.0) = 6.0 rad -> 6.0 - 2 pi.
  const Waypoint waypoint = make_waypoint(0.0, 0.0, -3.0);
  const Pose2d pose{0.0, 0.0, 3.0};
  const double expected_e_psi = -0.28318530717958623;

  const SpatialState actual = to_spatial_state(waypoint, pose);

  EXPECT_NEAR(actual.e_psi, expected_e_psi, 1e-12);
}

TEST(SpatialBicycleModel, ToPoseMovesLaterallyFromWaypoint)
{
  // e_y = 0.5 is 0.5 m north (left) of a path heading east.
  const Waypoint waypoint = make_waypoint(1.0, 2.0, 0.0);
  const double e_y = 0.5;
  const double e_psi = 0.1;
  const Pose2d expected{1.0, 2.5, 0.1};

  const Pose2d actual = to_pose(waypoint, e_y, e_psi);

  EXPECT_DOUBLE_EQ(actual.x, expected.x);
  EXPECT_DOUBLE_EQ(actual.y, expected.y);
  EXPECT_DOUBLE_EQ(actual.psi, expected.psi);
}

TEST(SpatialBicycleModel, LinearizeReturnsJacobianAroundReference)
{
  // A = [[1, ds, 0], [-kappa^2 ds, 1, 0], [-kappa / v ds, 0, 1]]
  //   = [[1, 0.6, 0], [-0.15, 1, 0], [-0.15, 0, 1]]
  // B = [[0, 0], [0, ds], [-ds / v^2, 0]] = [[0, 0], [0, 0.6], [-0.15, 0]]
  // f = [0, 0, ds / v] = [0, 0, 0.3]
  const LinearizedModel actual = linearize(v_ref, kappa_ref, delta_s);

  EXPECT_DOUBLE_EQ(actual.a[0][1], 0.6);
  EXPECT_DOUBLE_EQ(actual.a[1][0], -0.15);
  EXPECT_DOUBLE_EQ(actual.a[2][0], -0.15);
  EXPECT_DOUBLE_EQ(actual.a[2][2], 1.0);
  EXPECT_DOUBLE_EQ(actual.b[1][1], 0.6);
  EXPECT_DOUBLE_EQ(actual.b[2][0], -0.15);
  EXPECT_DOUBLE_EQ(actual.f[2], 0.3);
}

TEST(SpatialBicycleModel, LinearizeWithZeroVelocityDropsTimeTerms)
{
  const double zero_velocity = 0.0;

  const LinearizedModel actual = linearize(zero_velocity, kappa_ref, delta_s);

  EXPECT_DOUBLE_EQ(actual.a[2][0], 0.0);
  EXPECT_DOUBLE_EQ(actual.b[2][0], 0.0);
  EXPECT_DOUBLE_EQ(actual.f[2], 0.0);
}

TEST(SpatialBicycleModel, SafetyMarginIsWidthDividedBySqrtTwo)
{
  const double vehicle_width = 2.0;
  const double expected = 1.4142135623730951;  // 2 / sqrt(2)

  const double actual = safety_margin(vehicle_width);

  EXPECT_NEAR(actual, expected, 1e-15);
}

TEST(SpatialBicycleModel, VehicleStateUsesClosestWaypointAndItsDistance)
{
  // (5.2, 10.3) is closest to waypoint 4 (x = 5.0), which is 4 x 0.5 m from the first one.
  const ReferencePath path = *make_straight_path(make_open_map());
  const Pose2d pose_near_waypoint_4{5.2, path_y + 0.3, 0.0};
  VehicleState state;
  const int expected_wp_id = 4;
  const double expected_s = 2.0;

  update_vehicle_state(path, pose_near_waypoint_4, state);

  EXPECT_EQ(state.wp_id, expected_wp_id);
  EXPECT_DOUBLE_EQ(state.s, expected_s);
}

TEST(SpatialBicycleModel, CurrentWaypointIsNearerOfEnclosingWaypoints)
{
  // 2.3 m is between waypoint 4 (2.0 m) and 5 (2.5 m) and nearer to 5.
  const ReferencePath path = *make_straight_path(make_open_map());
  const double s_between_waypoints_4_and_5 = 2.3;
  const int expected = 5;

  const int actual = find_current_waypoint(path, s_between_waypoints_4_and_5);

  EXPECT_EQ(actual, expected);
}

TEST(SpatialBicycleModel, CurrentWaypointAtEndOfPathIsLastWaypoint)
{
  const ReferencePath path = *make_straight_path(make_open_map());
  const double s_beyond_end = 100.0;
  const int expected = path.size() - 1;

  const int actual = find_current_waypoint(path, s_beyond_end);

  EXPECT_EQ(actual, expected);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
