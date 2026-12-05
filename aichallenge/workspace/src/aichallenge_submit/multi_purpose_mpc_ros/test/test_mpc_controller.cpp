#include "mpc_controller.hpp"
#include "test_message_utils.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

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
    controller_(MpcController::create(
      config, make_open_map(), trajectory_, make_odometry(vehicle_x, path_y, vehicle_yaw, 0.0),
      rclcpp::Time(0)))
  {
  }

  ControlResult run(
    const double vehicle_speed, const bool control_enabled = true,
    const double lateral_offset = 0.0)
  {
    return run_with_odometry(
      make_odometry(vehicle_x, path_y + lateral_offset, vehicle_yaw, vehicle_speed),
      control_enabled);
  }

  ControlResult run_with_odometry(
    const nav_msgs::msg::Odometry & odometry, const bool control_enabled = true)
  {
    stamp_ns_ += control_period_ns;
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

TEST(MpcController, AccelerationLowPassStartsFromPreviousCommand)
{
  // With the gain 0.5 the command moves halfway from the previous command to a_max in every
  // cycle: 0.35 in the first cycle and 0.35 + (0.7 - 0.35) x 0.5 in the second one.
  MpcControllerConfig config = make_default_config();
  config.accel_low_pass_gain = 0.5;
  Driver driver(config, cruise_velocity);
  const double stopped = 0.0;
  driver.run(stopped);
  const float expected = 0.525F;

  const ControlResult actual = driver.run(stopped);

  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.acceleration, expected);
}

TEST(MpcController, SteeringLowPassStartsFromPreviousCommand)
{
  // With the gain 0.5 the command moves halfway from the previous command to the steering of the
  // MPC in every cycle. The previous command is 0 at the start.
  MpcControllerConfig config = make_default_config();
  config.steer_low_pass_gain = 0.5;
  Driver driver(config, cruise_velocity);

  const ControlResult first = driver.run(cruise_velocity, true, offset_to_left);
  const ControlResult second = driver.run(cruise_velocity, true, offset_to_left);

  ASSERT_NE(first.mpc.steering, 0.0);
  const double expected_first = 0.5 * first.mpc.steering;
  const double expected_second = expected_first + (second.mpc.steering - expected_first) * 0.5;
  EXPECT_NEAR(first.command_raw.lateral.steering_tire_angle, expected_first, 1e-6);
  EXPECT_NEAR(second.command_raw.lateral.steering_tire_angle, expected_second, 1e-6);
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

// Positions of the variables and the constraint rows of the QP (layout in mpc_qp.hpp).
QpLayout make_layout(const MpcControllerConfig & config)
{
  return QpLayout{static_cast<std::size_t>(config.horizon)};
}

// Creates the controller for the vehicle on the straight path in `map` and runs one cycle.
ControlResult run_one_cycle(const MpcControllerConfig & config, const OccupancyGridMap & map)
{
  const auto trajectory = make_straight_trajectory(cruise_velocity);
  const auto odometry = make_odometry(vehicle_x, path_y, vehicle_yaw, cruise_velocity);
  std::optional<MpcController> controller =
    MpcController::create(config, map, trajectory, odometry, rclcpp::Time(0));
  return controller->run(odometry, trajectory, rclcpp::Time(control_period_ns), true);
}

TEST(MpcController, FollowCenterOfDrivableAreaOfConfigSelectsTargetOfLateralPosition)
{
  // The road is wider on the right of the path (4 m) than on the left (3 m), so the middle of the
  // path bounds is not on the path. With follow_center_of_drivable_area the linear cost of e_y_1
  // is -Q[0] * (middle of its bounds); without it (as in the shipped configs) the target is the
  // path and the cost is 0.
  const OccupancyGridMap map = test::make_map(
    test::large_map_cells, test::large_map_cells,
    [](double, const double y) { return y >= path_y - 4.05 && y <= path_y + 3.05; });
  MpcControllerConfig follow_path = make_default_config();
  follow_path.follow_center_of_drivable_area = false;
  MpcControllerConfig follow_center = make_default_config();
  follow_center.follow_center_of_drivable_area = true;
  const QpLayout layout = make_layout(follow_center);
  const std::size_t e_y_1 = layout.state(1, StateIndex::e_y);
  const std::size_t e_y_1_bound_row = layout.bound_row(e_y_1);

  const ControlResult to_path = run_one_cycle(follow_path, map);
  const ControlResult to_center = run_one_cycle(follow_center, map);

  const QpProblem & problem = to_center.mpc.problem;
  const double middle = (problem.l[e_y_1_bound_row] + problem.u[e_y_1_bound_row]) / 2;
  ASSERT_LT(middle, -0.1);
  EXPECT_DOUBLE_EQ(problem.q[e_y_1], -follow_center.q[0] * middle);
  EXPECT_DOUBLE_EQ(to_path.mpc.problem.q[e_y_1], 0.0);
}

// ---- V2X obstacles ---------------------------------------------------------------------------
// With the default config (horizon 5, wp_id_offset 2), the horizon of the vehicle at waypoint 2
// starts at waypoint 4, and the path bounds of step n are those of waypoint 5 + n, in the row of
// the bounds of e_y_{n+1}.
constexpr int obstacle_step = 1;  // waypoint 6 (x = 6.0)

std::size_t lower_bound_row(const MpcControllerConfig & config, const int step)
{
  const QpLayout layout = make_layout(config);
  return layout.bound_row(layout.state(static_cast<std::size_t>(step + 1), StateIndex::e_y));
}

MpcControllerConfig make_obstacle_avoidance_config()
{
  MpcControllerConfig config = make_default_config();
  config.use_obstacle_avoidance = true;
  return config;
}

// One V2X message at t = 0. A single sample gives zero velocity, so the vehicle is predicted to
// stay at its position.
v2x_msgs::msg::V2XVehiclePositionArray make_v2x_msg(const std::vector<Point2d> & positions)
{
  v2x_msgs::msg::V2XVehiclePositionArray msg;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    v2x_msgs::msg::V2XVehiclePosition vehicle;
    vehicle.vehicle_id = "d" + std::to_string(i);
    vehicle.position.x = positions[i].x;
    vehicle.position.y = positions[i].y;
    msg.vehicles.push_back(vehicle);
  }
  return msg;
}

// V2X vehicle 1.5 m to the right of the path at the obstacle step. With vehicle_radius 0.5 m, the
// right side is free for 1.0 m only, instead of 6.0 m (max_width) on the open map. The safety
// margin (1.63 m) may be relaxed to solve the QP, so the lower bound rises by more than 3 m.
const Point2d v2x_vehicle_right_of_path{waypoint_x(5 + obstacle_step), path_y - 1.5};
constexpr double min_rise_of_lower_bound = 3.0;

TEST(MpcController, V2xVehicleRaisesLowerBoundFromNextCycle)
{
  const MpcControllerConfig config = make_obstacle_avoidance_config();
  Driver driver(config, cruise_velocity);
  const std::size_t row = lower_bound_row(config, obstacle_step);
  const double without_obstacle = driver.run(cruise_velocity).mpc.problem.l[row];

  driver.controller().update_v2x(make_v2x_msg({v2x_vehicle_right_of_path}));
  const ControlResult actual = driver.run(cruise_velocity);

  EXPECT_GT(actual.mpc.problem.l[row], without_obstacle + min_rise_of_lower_bound);
}

TEST(MpcController, V2xObstacleIsRemovedWhenVehicleIsNoLongerReported)
{
  const MpcControllerConfig config = make_obstacle_avoidance_config();
  Driver driver(config, cruise_velocity);
  const std::size_t row = lower_bound_row(config, obstacle_step);
  const double without_obstacle = driver.run(cruise_velocity).mpc.problem.l[row];
  driver.controller().update_v2x(make_v2x_msg({v2x_vehicle_right_of_path}));
  driver.run(cruise_velocity);

  driver.controller().update_v2x(make_v2x_msg({}));
  const ControlResult actual = driver.run(cruise_velocity);

  EXPECT_DOUBLE_EQ(actual.mpc.problem.l[row], without_obstacle);
}

TEST(MpcController, V2xObstacleIsDrawnAgainAfterReferencePathRebuild)
{
  // The rebuild resets the map to measure the path width without obstacles, and then the
  // obstacles are drawn again in the same cycle.
  const MpcControllerConfig config = make_obstacle_avoidance_config();
  Driver driver(config, cruise_velocity);
  const std::size_t row = lower_bound_row(config, obstacle_step);
  const int rebuild_interval = 100;
  const double without_obstacle = driver.run(cruise_velocity).mpc.problem.l[row];
  driver.controller().update_v2x(make_v2x_msg({v2x_vehicle_right_of_path}));
  ControlResult actual;

  for (int cycle = 2; cycle <= rebuild_interval; ++cycle) {
    actual = driver.run(cruise_velocity);
  }

  ASSERT_TRUE(actual.path_rebuilt);
  EXPECT_GT(actual.mpc.problem.l[row], without_obstacle + min_rise_of_lower_bound);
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

TEST(MpcController, FailedRebuildKeepsReferencePathAndReturnsLogMessage)
{
  // At the 100th cycle the trajectory is too short to build a reference path (0.4 m): the
  // controller keeps the path it has, goes on and reports the failure.
  const auto trajectory = make_straight_trajectory(cruise_velocity);
  const auto too_short_trajectory =
    make_trajectory({{2.0, path_y}, {2.4, path_y}}, cruise_velocity);
  const auto odometry = make_odometry(vehicle_x, path_y, vehicle_yaw, cruise_velocity);
  auto controller = MpcController::create(
    make_default_config(), make_open_map(), trajectory, odometry, rclcpp::Time(0));
  ASSERT_TRUE(controller.has_value());
  const int rebuild_interval = 100;
  for (int cycle = 1; cycle < rebuild_interval; ++cycle) {
    controller->run(odometry, trajectory, rclcpp::Time(cycle * control_period_ns), true);
  }

  const ControlResult actual = controller->run(
    odometry, too_short_trajectory, rclcpp::Time(rebuild_interval * control_period_ns), true);

  EXPECT_FALSE(actual.path_rebuilt);
  EXPECT_TRUE(actual.mpc.solved);
  ASSERT_FALSE(actual.log_messages.empty());
  EXPECT_EQ(actual.log_messages.front().kind, LogMessageKind::PathRebuildFailed);
}

TEST(MpcController, VMaxUpdateLimitsDecelerationInMetersPerSecond)
{
  // After v_max is changed to 10 km/h, the velocity command of about 5 m/s while decelerating is
  // clipped to 10 / 3.6 m/s.
  MpcControllerConfig config = make_default_config();
  Driver driver(config, fast_velocity);
  const double vehicle_speed = fast_velocity;
  const double speed_before_stop = driver.run(vehicle_speed).command_raw.longitudinal.speed;
  const double new_v_max_kmh = 10.0;
  config.v_max_kmh = new_v_max_kmh;
  driver.controller().update_tuning(config);
  const double expected = new_v_max_kmh / 3.6;

  const ControlResult actual = driver.run(vehicle_speed, false);

  ASSERT_GT(speed_before_stop + deceleration_per_cycle, expected);
  EXPECT_NEAR(actual.command_raw.longitudinal.speed, expected, 1e-6);
}

TEST(MpcController, VMaxUpdateKeepsReferenceVelocityOfTrajectory)
{
  // Raising v_max above the trajectory velocity does not change the reference velocity.
  // The linear cost of v_0 is -R[0] * v_ref.
  const MpcControllerConfig config = make_default_config();
  Driver driver(config, cruise_velocity);
  MpcControllerConfig new_config = config;
  new_config.v_max_kmh = 30.0;  // 8.33 m/s > cruise_velocity
  driver.controller().update_tuning(new_config);
  const std::size_t index_of_v0_cost = make_layout(config).input(0, InputIndex::v);
  const double expected = -config.r[0] * cruise_velocity;

  const ControlResult actual = driver.run(cruise_velocity);

  EXPECT_DOUBLE_EQ(actual.mpc.problem.q[index_of_v0_cost], expected);
}

TEST(MpcController, SteeringGainUpdateRescalesSteeringRateLimit)
{
  // The last upper bound of the QP is the steering change per step: steer_rate_max / gain times
  // the time of a step (waypoints 0.5 m apart at the cruise velocity).
  const MpcControllerConfig config = make_default_config();
  Driver driver(config, cruise_velocity);
  const double new_gain = 2.0;
  MpcControllerConfig new_config = config;
  new_config.steering_tire_angle_gain_var = new_gain;
  driver.controller().update_tuning(new_config);
  const double expected = config.steer_rate_max / new_gain * (0.5 / cruise_velocity);

  const ControlResult actual = driver.run(cruise_velocity);

  EXPECT_NEAR(actual.mpc.problem.u.back(), expected, 1e-12);
}

TEST(MpcController, WeightAndOffsetUpdatesAreUsedInNextSolve)
{
  // The diagonal of P is Q for the states of the steps 0 ... N - 1, QN for step N and R for the
  // inputs. One more waypoint of offset moves the start of the horizon by one waypoint.
  const MpcControllerConfig config = make_default_config();
  Driver driver(config, cruise_velocity);
  const int start_before = driver.run(cruise_velocity).mpc.horizon_start_wp_id;
  MpcControllerConfig new_config = config;
  new_config.q[0] = 1.0;
  new_config.qn[0] = 2.0;
  new_config.r[0] = 3.0;
  new_config.wp_id_offset = config.wp_id_offset + 1;
  driver.controller().update_tuning(new_config);
  const QpLayout layout = make_layout(config);
  const std::size_t q_e_y_column = layout.state(0, StateIndex::e_y);
  const std::size_t qn_e_y_column = layout.state(layout.horizon, StateIndex::e_y);
  const std::size_t r_v_column = layout.input(0, InputIndex::v);

  const ControlResult actual = driver.run(cruise_velocity);

  const CscMatrix & p = actual.mpc.problem.p;
  // Each column of P has one entry, on the diagonal.
  const auto diagonal = [&p](const std::size_t column) {
    return p.values[static_cast<std::size_t>(p.col_pointers[column])];
  };
  EXPECT_DOUBLE_EQ(diagonal(q_e_y_column), 1.0);
  EXPECT_DOUBLE_EQ(diagonal(qn_e_y_column), 2.0);
  EXPECT_DOUBLE_EQ(diagonal(r_v_column), 3.0);
  EXPECT_EQ(actual.mpc.horizon_start_wp_id, start_before + 1);
}

TEST(MpcController, LowPassGainUpdatesAreUsedInNextCycle)
{
  // Gain 0.5 for the acceleration: 0 + (0.7 - 0) x 0.5 from the stopped vehicle.
  // Gain 0 for the steering: the command keeps the previous steering 0 although the vehicle is
  // off the path.
  MpcControllerConfig config = make_default_config();
  Driver driver(config, cruise_velocity);
  config.accel_low_pass_gain = 0.5;
  config.steer_low_pass_gain = 0.0;
  driver.controller().update_tuning(config);
  const double stopped = 0.0;
  const float expected_acceleration = 0.35F;

  const ControlResult actual = driver.run(stopped, true, offset_to_left);

  ASSERT_NE(actual.mpc.steering, 0.0);
  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.acceleration, expected_acceleration);
  EXPECT_FLOAT_EQ(actual.command_raw.lateral.steering_tire_angle, 0.0F);
}

std::size_t count_messages(const ControlResult & result, const LogMessageKind kind)
{
  return static_cast<std::size_t>(std::count_if(
    result.log_messages.begin(), result.log_messages.end(),
    [kind](const LogMessage & m) { return m.kind == kind; }));
}

bool is_finite(const autoware_auto_control_msgs::msg::AckermannControlCommand & command)
{
  return std::isfinite(command.longitudinal.speed) &&
         std::isfinite(command.longitudinal.acceleration) &&
         std::isfinite(command.lateral.steering_tire_angle);
}

TEST(MpcController, NanPositionOfOdometryGivesStopCommand)
{
  // With a NaN position the steering of the MPC is NaN (OSQP still reports "solved"). The command
  // of that cycle is the stop command: velocity 0, a_min and the steering of the previous cycle.
  Driver driver(make_default_config(), cruise_velocity);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const ControlResult previous = driver.run(cruise_velocity, true, offset_to_left);
  const float expected_steering = previous.command_raw.lateral.steering_tire_angle;
  ASSERT_NE(expected_steering, 0.0F);

  const ControlResult actual =
    driver.run_with_odometry(make_odometry(nan, path_y, vehicle_yaw, cruise_velocity));

  ASSERT_TRUE(std::isnan(actual.mpc.steering));
  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.speed, 0.0F);
  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.acceleration, static_cast<float>(a_min));
  EXPECT_FLOAT_EQ(actual.command_raw.lateral.steering_tire_angle, expected_steering);
  EXPECT_TRUE(is_finite(actual.command));
  EXPECT_EQ(count_messages(actual, LogMessageKind::CommandNotFinite), 1U);
}

TEST(MpcController, NanVelocityOfOdometryGivesStopCommand)
{
  // The acceleration command is made from the velocity of the odometry, so it would be NaN.
  Driver driver(make_default_config(), cruise_velocity);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  driver.run(cruise_velocity);

  const ControlResult actual = driver.run(nan);

  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.speed, 0.0F);
  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.acceleration, static_cast<float>(a_min));
  EXPECT_TRUE(is_finite(actual.command));
  EXPECT_EQ(count_messages(actual, LogMessageKind::CommandNotFinite), 1U);
}

TEST(MpcController, InfiniteCommandGivesStopCommand)
{
  // An infinite gain of the low-pass filter (the parameters reject it, the config given here does
  // not) makes the acceleration command infinite: 0 + (0.7 - 0) x infinity.
  MpcControllerConfig config = make_default_config();
  config.accel_low_pass_gain = std::numeric_limits<double>::infinity();
  Driver driver(config, cruise_velocity);
  const double stopped = 0.0;

  const ControlResult actual = driver.run(stopped);

  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.speed, 0.0F);
  EXPECT_FLOAT_EQ(actual.command_raw.longitudinal.acceleration, static_cast<float>(a_min));
  EXPECT_TRUE(is_finite(actual.command));
  EXPECT_EQ(count_messages(actual, LogMessageKind::CommandNotFinite), 1U);
}

TEST(MpcController, CommandsAreNormalAgainAfterNanInOdometry)
{
  // One odometry with a NaN position must not stay in the commands: the previous steering and
  // acceleration are the inputs of the low-pass filters, which would keep a NaN for ever. The
  // velocity of the MPC is still NaN in the next cycle (from its previous solution), so the
  // commands are checked from the cycle after it.
  Driver driver(make_default_config(), cruise_velocity);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  driver.run(cruise_velocity, true, offset_to_left);
  driver.run_with_odometry(make_odometry(nan, path_y, vehicle_yaw, cruise_velocity));
  const int cycles_after_nan = 5;

  for (int cycle = 1; cycle <= cycles_after_nan; ++cycle) {
    const ControlResult actual = driver.run(cruise_velocity, true, offset_to_left);

    EXPECT_TRUE(is_finite(actual.command)) << "cycle " << cycle;
    EXPECT_TRUE(is_finite(actual.command_raw)) << "cycle " << cycle;
    if (cycle >= 2) {
      EXPECT_GT(actual.command.longitudinal.speed, 0.0F) << "cycle " << cycle;
      EXPECT_EQ(count_messages(actual, LogMessageKind::CommandNotFinite), 0U) << "cycle " << cycle;
    }
  }
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
