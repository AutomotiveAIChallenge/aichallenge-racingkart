#include "message_conversion.hpp"
#include "test_message_utils.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::make_odometry;
using test::make_open_map;
using test::make_straight_trajectory;
using test::path_y;
using test::straight_path_size;

TEST(MessageConversion, YawFromQuaternionOfRotationAroundZ)
{
  const double yaw = 0.5;
  const double qz = std::sin(yaw / 2.0);
  const double qw = std::cos(yaw / 2.0);
  const double expected = yaw;

  const double actual = yaw_from_quaternion(0.0, 0.0, qz, qw);

  EXPECT_NEAR(actual, expected, 1e-12);
}

TEST(MessageConversion, YawFromQuaternionAtPitchOfNinetyDegrees)
{
  // Pitch = +90 deg (sarg = 1): the gimbal-lock branch 2 atan2(qy, qx) = 2 x pi / 2.
  const double qy = std::sqrt(0.5);
  const double qw = std::sqrt(0.5);
  const double expected = pi;

  const double actual = yaw_from_quaternion(0.0, qy, 0.0, qw);

  EXPECT_NEAR(actual, expected, 1e-12);
}

TEST(MessageConversion, PoseIsPositionAndYawOfOdometry)
{
  const double yaw = 0.5;
  const auto odometry = make_odometry(1.0, 2.0, yaw, 3.0);

  const Pose2d actual = odometry_to_pose(odometry);

  EXPECT_DOUBLE_EQ(actual.x, 1.0);
  EXPECT_DOUBLE_EQ(actual.y, 2.0);
  EXPECT_NEAR(actual.psi, yaw, 1e-12);
}

TEST(MessageConversion, ReferencePathHasVelocityOfTrajectory)
{
  // The straight trajectory gives the 20 waypoints of the straight test path.
  const double velocity = 3.0;
  const auto trajectory = make_straight_trajectory(velocity);

  const auto actual =
    create_reference_path(make_open_map(), trajectory, test::make_straight_path_params());

  ASSERT_TRUE(actual.has_value());
  ASSERT_EQ(actual->size(), straight_path_size);
  for (const Waypoint & wp : actual->waypoints()) {
    EXPECT_DOUBLE_EQ(wp.y, path_y);
    EXPECT_DOUBLE_EQ(wp.v_ref, velocity);
  }
}

TEST(MessageConversion, CommandHasStampInAllPartsAndGivenValues)
{
  const rclcpp::Time stamp(12, 500000000, RCL_ROS_TIME);
  const double speed = 3.0;
  const double steering = 0.1;
  const double acceleration = -0.5;

  const auto actual = create_command(stamp, speed, steering, acceleration);

  EXPECT_EQ(rclcpp::Time(actual.stamp), stamp);
  EXPECT_EQ(rclcpp::Time(actual.lateral.stamp), stamp);
  EXPECT_EQ(rclcpp::Time(actual.longitudinal.stamp), stamp);
  EXPECT_FLOAT_EQ(actual.longitudinal.speed, 3.0F);
  EXPECT_FLOAT_EQ(actual.lateral.steering_tire_angle, 0.1F);
  EXPECT_FLOAT_EQ(actual.longitudinal.acceleration, -0.5F);
}

TEST(MessageConversion, PredictionMarkerHasOneSphereForEachPosition)
{
  const std::vector<Point2d> prediction{{1.0, 2.0}, {3.0, 4.0}};

  const auto actual = create_prediction_marker(prediction, "map");

  ASSERT_EQ(actual.markers.size(), prediction.size());
  EXPECT_EQ(actual.markers[1].header.frame_id, "map");
  EXPECT_DOUBLE_EQ(actual.markers[1].pose.position.x, 3.0);
  EXPECT_DOUBLE_EQ(actual.markers[1].pose.position.y, 4.0);
}

TEST(MessageConversion, ReferencePathMarkerOfOpenPathHasLineBetweenEachPairOfWaypoints)
{
  // 20 waypoints: 19 lines, the last one ends at the last waypoint.
  const OccupancyGridMap map = make_open_map();
  const ReferencePath path = *test::make_straight_path(map);
  const Waypoint & last = path.waypoints().back();

  const auto actual = reference_path_to_marker(path, "map");

  ASSERT_EQ(actual.markers.size(), path.waypoints().size() - 1);
  ASSERT_EQ(actual.markers.back().points.size(), 2U);
  EXPECT_DOUBLE_EQ(actual.markers.back().points[1].x, last.x);
  EXPECT_DOUBLE_EQ(actual.markers.back().points[1].y, last.y);
}

TEST(MessageConversion, ReferencePathMarkerOfCircularPathIsClosed)
{
  // One line for each waypoint: the last one goes from the last waypoint back to the first one.
  const OccupancyGridMap map = make_open_map();
  const ReferencePath path = *test::make_circle_path(map);
  const Waypoint & first = path.waypoints().front();
  const Waypoint & last = path.waypoints().back();

  const auto actual = reference_path_to_marker(path, "map");

  ASSERT_EQ(actual.markers.size(), path.waypoints().size());
  ASSERT_EQ(actual.markers.back().points.size(), 2U);
  EXPECT_DOUBLE_EQ(actual.markers.back().points[0].x, last.x);
  EXPECT_DOUBLE_EQ(actual.markers.back().points[0].y, last.y);
  EXPECT_DOUBLE_EQ(actual.markers.back().points[1].x, first.x);
  EXPECT_DOUBLE_EQ(actual.markers.back().points[1].y, first.y);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
