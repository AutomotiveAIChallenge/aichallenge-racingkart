#include "mpc_controller.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::make_default_config;
using test::make_odometry;
using test::make_open_map;
using test::make_straight_trajectory;
using test::make_trajectory;
using test::path_y;
using test::waypoint_x;

// Default config: 40 Hz, a_min = -1.6 m/s^2, a_max = 0.7 m/s^2, steering gain 1.639.
constexpr std::int64_t control_period_ns = 25000000;  // 1 / 40 Hz
constexpr double control_period = 0.025;
constexpr double a_min = -1.6;
constexpr double a_max = 0.7;
constexpr double steering_gain = 1.639;
// The velocity command decreases by a_min * dt per cycle after a stop request.
constexpr double deceleration_per_cycle = a_min * control_period;  // -0.04 m/s

// Vehicle on the straight path at waypoint 2, and 0.3 m to the left of it.
const double vehicle_x = waypoint_x(2);
const double vehicle_yaw = 0.0;
constexpr double offset_to_left = 0.3;

// Trajectory velocities (all below v_max = 20 km/h = 5.56 m/s).
constexpr double cruise_velocity = 3.0;
constexpr double fast_velocity = 5.0;

// Controller created at t = 0 and run every control period.
class Driver
{
public:
  Driver(const MpcControllerConfig & config, const double trajectory_velocity)
  : trajectory_(make_straight_trajectory(trajectory_velocity)),
    controller_(
      MpcController::create(
        config, make_open_map(), trajectory_, make_odometry(vehicle_x, path_y, vehicle_yaw, 0.0),
        rclcpp::Time(0)))
  {
  }

  ControlResult run(
    const double vehicle_speed, const bool control_enabled = true,
    const double lateral_offset = 0.0)
  {
    stamp_ns_ += control_period_ns;
    const auto odometry =
      make_odometry(vehicle_x, path_y + lateral_offset, vehicle_yaw, vehicle_speed);
    return controller_->run(odometry, trajectory_, rclcpp::Time(stamp_ns_), control_enabled);
  }

  MpcController & controller() { return *controller_; }

private:
  autoware_auto_planning_msgs::msg::Trajectory trajectory_;
  std::optional<MpcController> controller_;
  std::int64_t stamp_ns_{0};
};

TEST(MpcController, CreateFailsWhenTrajectoryIsTooShort)
{
  // 0.4 m (< resolution 0.5 m) is too short to build the reference path.
  const auto too_short_trajectory =
    make_trajectory({{2.0, path_y}, {2.4, path_y}}, cruise_velocity);
  const auto odometry = make_odometry(2.0, path_y, vehicle_yaw, 0.0);

  const auto actual = MpcController::create(
    make_default_config(), make_open_map(), too_short_trajectory, odometry, rclcpp::Time(0));

  EXPECT_FALSE(actual.has_value());
}

TEST(MpcController, AccelerationIsClippedToAMax)
{
  // 100 x (3 - 0) m/s^2 is clipped to a_max.
  Driver driver(make_default_config(), cruise_velocity);
  const double stopped = 0.0;
  const float expected = static_cast<float>(a_max);

  const ControlResult actual = driver.run(stopped);

  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.acceleration, expected);
}

TEST(MpcController, AccelerationIsClippedToAMin)
{
  // 100 x (3 - 5) m/s^2 is clipped to a_min.
  Driver driver(make_default_config(), cruise_velocity);
  const double faster_than_reference = 5.0;
  const float expected = static_cast<float>(a_min);

  const ControlResult actual = driver.run(faster_than_reference);

  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.acceleration, expected);
}

TEST(MpcController, AccelerationLowPassMovesHalfwayWithGainHalf)
{
  // The previous acceleration is 0 at the start: 0 + (0.7 - 0) x 0.5.
  MpcControllerConfig config = make_default_config();
  config.accel_low_pass_gain = 0.5;
  Driver driver(config, cruise_velocity);
  const double stopped = 0.0;
  const float expected = 0.35F;

  const ControlResult actual = driver.run(stopped);

  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.acceleration, expected);
}

TEST(MpcController, StopRequestDecreasesVelocityCommandByAMinPerCycle)
{
  Driver driver(make_default_config(), cruise_velocity);
  const double vehicle_speed = cruise_velocity;
  const double speed_before_stop = driver.run(vehicle_speed).command_raw.longitudinal.speed;
  const double expected = speed_before_stop + deceleration_per_cycle;

  const ControlResult actual = driver.run(vehicle_speed, false);

  EXPECT_NEAR(actual.command_raw.longitudinal.speed, expected, 1e-6);
}

TEST(MpcController, StopRequestGivesZeroVelocityCommandBelowThreshold)
{
  // With v_max = 1 km/h (0.28 m/s) the previous command is below the 0.5 m/s stop threshold.
  MpcControllerConfig config = make_default_config();
  config.v_max_kmh = 1.0;
  Driver driver(config, cruise_velocity);
  const double vehicle_speed = 0.2;
  driver.run(vehicle_speed);
  const float expected = 0.0F;

  const ControlResult actual = driver.run(vehicle_speed, false);

  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.speed, expected);
}

TEST(MpcController, SteeringGainIsAppliedOnlyToCommand)
{
  Driver driver(make_default_config(), cruise_velocity);
  const double vehicle_speed = cruise_velocity;

  const ControlResult actual = driver.run(vehicle_speed, true, offset_to_left);

  ASSERT_NE(actual.command_raw.lateral.steering_tire_angle, 0.0F);
  EXPECT_NEAR(
    actual.command.lateral.steering_tire_angle,
    actual.command_raw.lateral.steering_tire_angle * steering_gain, 1e-6);
}

TEST(MpcController, PredictionMarkerIsCreatedEveryTenCycles)
{
  // floor(40 Hz / 4) = 10 cycles (about 0.25 s).
  Driver driver(make_default_config(), cruise_velocity);
  const int marker_interval = 10;

  for (int cycle = 1; cycle <= marker_interval; ++cycle) {
    const ControlResult actual = driver.run(cruise_velocity);

    EXPECT_EQ(actual.prediction_marker.has_value(), cycle == marker_interval) << "cycle " << cycle;
  }
}

TEST(MpcController, PredictionMarkerIsCreatedEveryCycleBelowFourHertz)
{
  // floor(2 Hz / 4) = 0 cycles is raised to 1.
  MpcControllerConfig config = make_default_config();
  config.control_rate = 2.0;
  Driver driver(config, cruise_velocity);
  const int cycles = 3;

  for (int cycle = 1; cycle <= cycles; ++cycle) {
    const ControlResult actual = driver.run(cruise_velocity);

    EXPECT_TRUE(actual.prediction_marker.has_value()) << "cycle " << cycle;
  }
}

TEST(MpcController, MarkersUseFrameOfTrajectory)
{
  // The prediction marker is created at the 10th cycle.
  const std::string trajectory_frame = "odom";
  auto trajectory = make_straight_trajectory(cruise_velocity);
  trajectory.header.frame_id = trajectory_frame;
  const auto odometry = make_odometry(vehicle_x, path_y, vehicle_yaw, cruise_velocity);
  auto controller = MpcController::create(
    make_default_config(), make_open_map(), trajectory, odometry, rclcpp::Time(0));
  ASSERT_TRUE(controller.has_value());
  const int marker_interval = 10;
  ControlResult result;

  for (int cycle = 1; cycle <= marker_interval; ++cycle) {
    result = controller->run(odometry, trajectory, rclcpp::Time(cycle * control_period_ns), true);
  }
  const auto reference_path_marker = controller->create_reference_path_marker();

  ASSERT_TRUE(result.prediction_marker.has_value());
  ASSERT_FALSE(result.prediction_marker->markers.empty());
  EXPECT_EQ(result.prediction_marker->markers.front().header.frame_id, trajectory_frame);
  ASSERT_FALSE(reference_path_marker.markers.empty());
  EXPECT_EQ(reference_path_marker.markers.front().header.frame_id, trajectory_frame);
}

TEST(MpcController, ReferencePathIsRebuiltEveryHundredCycles)
{
  Driver driver(make_default_config(), cruise_velocity);
  const int rebuild_interval = 100;

  for (int cycle = 1; cycle <= rebuild_interval; ++cycle) {
    const ControlResult actual = driver.run(cruise_velocity);

    EXPECT_EQ(actual.path_rebuilt, cycle == rebuild_interval) << "cycle " << cycle;
  }
}

TEST(MpcController, VMaxUpdateLimitsDecelerationInMetersPerSecond)
{
  // After v_max is changed to 10 km/h, the velocity command of about 5 m/s while decelerating is
  // clipped to 10 / 3.6 m/s.
  Driver driver(make_default_config(), fast_velocity);
  const double vehicle_speed = fast_velocity;
  const double speed_before_stop = driver.run(vehicle_speed).command_raw.longitudinal.speed;
  const double new_v_max_kmh = 10.0;
  TuningUpdate update;
  update.v_max_kmh = new_v_max_kmh;
  driver.controller().update_tuning(update);
  const double expected = new_v_max_kmh / 3.6;

  const ControlResult actual = driver.run(vehicle_speed, false);

  ASSERT_GT(speed_before_stop + deceleration_per_cycle, expected);
  EXPECT_NEAR(actual.command_raw.longitudinal.speed, expected, 1e-6);
}

TEST(MpcController, VMaxUpdateKeepsReferenceVelocityOfTrajectory)
{
  // Raising v_max above the trajectory velocity does not change the reference velocity.
  // The linear cost of v_0 is -R[0] * v_ref, after the 3 x (N + 1) state entries.
  const MpcControllerConfig config = make_default_config();
  Driver driver(config, cruise_velocity);
  TuningUpdate update;
  update.v_max_kmh = 30.0;  // 8.33 m/s > cruise_velocity
  driver.controller().update_tuning(update);
  const std::size_t index_of_v0_cost = static_cast<std::size_t>(n_states * (config.horizon + 1));
  const double expected = -config.r[0] * cruise_velocity;

  const ControlResult actual = driver.run(cruise_velocity);

  EXPECT_DOUBLE_EQ(actual.solver.problem.q[index_of_v0_cost], expected);
}

TEST(MpcController, SteeringGainUpdateRescalesSteeringRateLimit)
{
  // The last upper bound of the QP is the steering change per cycle,
  // steer_rate_max / gain / control_rate.
  const MpcControllerConfig config = make_default_config();
  Driver driver(config, cruise_velocity);
  const double new_gain = 2.0;
  TuningUpdate update;
  update.steering_tire_angle_gain_var = new_gain;
  driver.controller().update_tuning(update);
  const double expected = config.steer_rate_max / new_gain / config.control_rate;

  const ControlResult actual = driver.run(cruise_velocity);

  EXPECT_NEAR(actual.solver.problem.u.back(), expected, 1e-12);
}

TEST(MpcController, ApplyTuningWritesOnlySetValuesToConfig)
{
  // v_max stays in km/h in the config; the values that are not set keep the config values.
  MpcControllerConfig config = make_default_config();
  const MpcControllerConfig original = config;
  const double new_v_max_kmh = 10.0;
  const double new_q1 = 1.0;
  const int new_wp_id_offset = 5;
  TuningUpdate update;
  update.v_max_kmh = new_v_max_kmh;
  update.q[1] = new_q1;
  update.wp_id_offset = new_wp_id_offset;

  apply_tuning(config, update);

  EXPECT_DOUBLE_EQ(config.v_max_kmh, new_v_max_kmh);
  EXPECT_DOUBLE_EQ(config.q[0], original.q[0]);
  EXPECT_DOUBLE_EQ(config.q[1], new_q1);
  EXPECT_DOUBLE_EQ(config.q[2], original.q[2]);
  EXPECT_EQ(config.wp_id_offset, new_wp_id_offset);
  EXPECT_DOUBLE_EQ(config.ay_max, original.ay_max);
  EXPECT_DOUBLE_EQ(config.steering_tire_angle_gain_var, original.steering_tire_angle_gain_var);
}

TEST(MpcController, YawFromQuaternionOfRotationAroundZ)
{
  const double yaw = 0.5;
  const double qz = std::sin(yaw / 2.0);
  const double qw = std::cos(yaw / 2.0);
  const double expected = yaw;

  const double actual = yaw_from_quaternion(0.0, 0.0, qz, qw);

  EXPECT_NEAR(actual, expected, 1e-12);
}

TEST(MpcController, YawFromQuaternionAtPitchOfNinetyDegrees)
{
  // Pitch = +90 deg (sarg = 1): the gimbal-lock branch 2 atan2(qy, qx) = 2 x pi / 2.
  const double qy = std::sqrt(0.5);
  const double qw = std::sqrt(0.5);
  const double expected = pi;

  const double actual = yaw_from_quaternion(0.0, qy, 0.0, qw);

  EXPECT_NEAR(actual, expected, 1e-12);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
