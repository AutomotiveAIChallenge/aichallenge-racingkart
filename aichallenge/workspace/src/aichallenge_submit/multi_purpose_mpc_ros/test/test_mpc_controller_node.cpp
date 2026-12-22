// Integration test of MpcControllerNode: checks the wiring of the node (parameters, subscriptions,
// timer and publisher) with the config, the map and the trajectory of each course. The control
// logic is covered by the unit tests.
// Also the unit tests of is_stale(), the input check of the node.

#include "mpc_controller_node.hpp"
#include "tuning.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <v2x_msgs/msg/v2_x_vehicle_position_array.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using autoware_auto_control_msgs::msg::AckermannControlCommand;
using autoware_auto_planning_msgs::msg::Trajectory;
using nav_msgs::msg::Odometry;
using v2x_msgs::msg::V2XVehiclePositionArray;

// A course: its config (with its occupancy grid map) and the trajectory that
// simple_trajectory_generator publishes for it.
struct Course
{
  const char * config_file;
  const char * trajectory_csv;
};
constexpr Course default_course{"config/config.yaml", "data/raceline_awsim_30km.csv"};
constexpr Course kashiwanoha{
  "config/config_kashiwanoha.yaml", "data/kashiwanoha/raceline_awsim_30km.csv"};
constexpr std::chrono::seconds timeout{10};

// Reads the CSV of simple_trajectory_generator (x, y, z, x_quat, y_quat, z_quat, w_quat, speed).
Trajectory read_trajectory_csv(const std::string & path)
{
  Trajectory trajectory;
  trajectory.header.frame_id = "map";
  std::ifstream file(path);
  std::string line;
  std::getline(file, line);  // header
  while (std::getline(file, line)) {
    std::stringstream ss(line);
    std::vector<double> values;
    std::string token;
    while (std::getline(ss, token, ',')) {
      values.push_back(std::stod(token));
    }
    autoware_auto_planning_msgs::msg::TrajectoryPoint p;
    p.pose.position.x = values[0];
    p.pose.position.y = values[1];
    p.pose.orientation.z = values[5];
    p.pose.orientation.w = values[6];
    p.longitudinal_velocity_mps = static_cast<float>(values[7]);
    trajectory.points.push_back(p);
  }
  return trajectory;
}

// Odometry at the first point of the trajectory, heading along it and standing still.
Odometry make_odometry_at_start(const Trajectory & trajectory)
{
  Odometry odometry;
  odometry.header.frame_id = "map";
  odometry.pose.pose = trajectory.points.front().pose;
  return odometry;
}

// The node under test and a helper node that publishes its inputs and receives its command.
class NodeHarness
{
public:
  explicit NodeHarness(
    const Course & course, const std::vector<rclcpp::Parameter> & extra_parameters = {})
  {
    trajectory_ = read_trajectory_csv(
      ament_index_cpp::get_package_share_directory("simple_trajectory_generator") + "/" +
      course.trajectory_csv);
    odometry_ = make_odometry_at_start(trajectory_);

    const std::string share = ament_index_cpp::get_package_share_directory("multi_purpose_mpc_ros");
    std::vector<rclcpp::Parameter> parameters{{"config_path", share + "/" + course.config_file}};
    parameters.insert(parameters.end(), extra_parameters.begin(), extra_parameters.end());
    node_ =
      std::make_shared<MpcControllerNode>(rclcpp::NodeOptions().parameter_overrides(parameters));

    io_node_ = std::make_shared<rclcpp::Node>("mpc_controller_node_test");
    odometry_pub_ = io_node_->create_publisher<Odometry>("/localization/kinematic_state", 1);
    trajectory_pub_ = io_node_->create_publisher<Trajectory>(
      "planning/scenario_planning/trajectory", rclcpp::QoS(1).best_effort());
    stop_request_pub_ =
      io_node_->create_publisher<std_msgs::msg::Empty>("/control/mpc/stop_request", 1);
    control_mode_request_pub_ =
      io_node_->create_publisher<std_msgs::msg::Bool>("control/control_mode_request_topic", 1);
    v2x_pub_ = io_node_->create_publisher<V2XVehiclePositionArray>("/v2x/vehicle_positions", 1);
    command_sub_ = io_node_->create_subscription<AckermannControlCommand>(
      "/control/command/control_cmd", 1,
      [this](const AckermannControlCommand::ConstSharedPtr msg) { received_ = msg; });
    executor_.add_node(node_);
    executor_.add_node(io_node_);
  }

  // Publishes the inputs and spins until a command received after this call satisfies the
  // condition. Returns false when no such command arrives within the timeout. The condition is
  // called once for each received command (the latest one, when several arrive in one spin).
  // each_cycle, when given, is called before each spin (to publish a request until it takes
  // effect).
  bool spin_until(
    const std::function<bool(const AckermannControlCommand &)> & condition,
    const std::function<void()> & each_cycle = nullptr)
  {
    received_.reset();
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      // Fresh stamps, as the real inputs have (older ones are reported as stale).
      odometry_.header.stamp = io_node_->now();
      trajectory_.header.stamp = odometry_.header.stamp;
      odometry_pub_->publish(odometry_);
      trajectory_pub_->publish(trajectory_);
      if (each_cycle) {
        each_cycle();
      }
      executor_.spin_some(std::chrono::milliseconds(50));
      if (!received_) {
        continue;
      }
      // Taken out, so that the same command is not given to the condition again.
      const AckermannControlCommand::ConstSharedPtr command = received_;
      received_.reset();
      if (condition(*command)) {
        return true;
      }
    }
    return false;
  }

  // Spins without publishing the odometry and the trajectory, so the controller is not created.
  void spin_before_inputs(const std::function<void()> & each_cycle, const int cycles)
  {
    for (int i = 0; i < cycles; ++i) {
      each_cycle();
      executor_.spin_some(std::chrono::milliseconds(50));
    }
  }

  void publish_stop_request() { stop_request_pub_->publish(std_msgs::msg::Empty()); }
  void publish_control_mode_request()
  {
    std_msgs::msg::Bool msg;
    msg.data = true;
    control_mode_request_pub_->publish(msg);
  }
  // A V2X vehicle 50 m beside the start of the trajectory, far from the path.
  void publish_v2x_vehicle_far_from_path()
  {
    V2XVehiclePositionArray msg;
    msg.header.stamp = io_node_->now();
    v2x_msgs::msg::V2XVehiclePosition vehicle;
    vehicle.vehicle_id = "d1";
    vehicle.position.x = odometry_.pose.pose.position.x + 50.0;
    vehicle.position.y = odometry_.pose.pose.position.y;
    msg.vehicles.push_back(vehicle);
    v2x_pub_->publish(msg);
  }

  MpcControllerNode & node() { return *node_; }

private:
  Trajectory trajectory_;
  Odometry odometry_;
  std::shared_ptr<MpcControllerNode> node_;
  rclcpp::Node::SharedPtr io_node_;
  rclcpp::Publisher<Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<Trajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_request_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr control_mode_request_pub_;
  rclcpp::Publisher<V2XVehiclePositionArray>::SharedPtr v2x_pub_;
  rclcpp::Subscription<AckermannControlCommand>::SharedPtr command_sub_;
  AckermannControlCommand::ConstSharedPtr received_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

// Largest velocity command expected with v_max = 1 m/s [m/s]. OSQP keeps the bounds of the QP only
// within its tolerance (eps_abs + eps_rel x the largest value of the solution), so the command
// can be a little above v_max. 5 % is allowed here.
constexpr float one_meter_per_second_with_tolerance = 1.05F;

// Conditions on the velocity command (the vehicle of the test stands still at the start).
bool is_driving(const AckermannControlCommand & command)
{
  return command.longitudinal.speed > 0.0F;
}
bool is_stopped(const AckermannControlCommand & command)
{
  return command.longitudinal.speed == 0.0F;
}
// Clearly above 1 m/s: reached with the v_max of the config (20 km/h), not with v_max = 3.6 km/h.
bool is_above_one_meter_per_second(const AckermannControlCommand & command)
{
  return command.longitudinal.speed > 1.1F;
}

// v_max of 1 m/s as the parameter value [km/h], and the number of commands checked with it.
constexpr double one_meter_per_second_in_kmh = 3.6;
constexpr int n_checked_commands = 20;

// Spins until n driving commands are received and returns the largest velocity command among
// them. Returns std::nullopt when they do not arrive within the timeout.
std::optional<float> max_speed_of_driving_commands(NodeHarness & harness, const int n)
{
  float max_speed = 0.0F;
  int n_driving_commands = 0;
  const bool received = harness.spin_until([&](const AckermannControlCommand & command) {
    if (is_driving(command)) {
      max_speed = std::max(max_speed, command.longitudinal.speed);
      ++n_driving_commands;
    }
    return n_driving_commands >= n;
  });
  if (!received) {
    return std::nullopt;
  }
  return max_speed;
}

class MpcControllerNodeTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(MpcControllerNodeTest, PublishesControlCommandAfterReceivingOdometryAndTrajectory)
{
  NodeHarness harness(default_course);

  EXPECT_TRUE(harness.spin_until(is_driving)) << "no command within " << timeout.count() << " s";
}

TEST_F(MpcControllerNodeTest, PublishesControlCommandOnKashiwanoha)
{
  // The config, the map and the trajectory of the other course.
  NodeHarness harness(kashiwanoha);

  EXPECT_TRUE(harness.spin_until(is_driving)) << "no command within " << timeout.count() << " s";
}

TEST_F(MpcControllerNodeTest, RejectsInvalidTuningParameterAndKeepsCurrentValue)
{
  NodeHarness harness(default_course);
  const double expected_v_max = harness.node().get_parameter("v_max").as_double();
  const double negative_v_max = -1.0;

  const auto actual = harness.node().set_parameter(rclcpp::Parameter("v_max", negative_v_max));

  EXPECT_FALSE(actual.successful);
  EXPECT_FALSE(actual.reason.empty());
  EXPECT_DOUBLE_EQ(harness.node().get_parameter("v_max").as_double(), expected_v_max);
}

TEST_F(MpcControllerNodeTest, TuningParameterChangedAtRunTimeIsUsedByController)
{
  // The velocity command is above 1 m/s with the v_max of the config (20 km/h). After v_max is
  // set to 3.6 km/h, the commands are at most about 1 m/s.
  NodeHarness harness(default_course);
  const auto is_within_new_limit = [](const AckermannControlCommand & command) {
    return command.longitudinal.speed > 0.0F &&
           command.longitudinal.speed <= one_meter_per_second_with_tolerance;
  };
  ASSERT_TRUE(harness.spin_until(is_above_one_meter_per_second));

  const auto result =
    harness.node().set_parameter(rclcpp::Parameter("v_max", one_meter_per_second_in_kmh));

  EXPECT_TRUE(result.successful);
  EXPECT_TRUE(harness.spin_until(is_within_new_limit));
}

TEST_F(MpcControllerNodeTest, TuningParameterGivenAtStartupIsUsedByController)
{
  // The v_max of the config is 20 km/h. The node is started with v_max = 3.6 km/h (as with <param>
  // in a launch file), so the commands are at most about 1 m/s.
  NodeHarness harness(default_course, {rclcpp::Parameter("v_max", one_meter_per_second_in_kmh)});

  const std::optional<float> max_speed = max_speed_of_driving_commands(harness, n_checked_commands);

  ASSERT_TRUE(max_speed.has_value()) << "no commands within " << timeout.count() << " s";
  EXPECT_LE(*max_speed, one_meter_per_second_with_tolerance);
}

TEST_F(MpcControllerNodeTest, TuningParameterChangedBeforeControllerIsCreatedIsUsed)
{
  // Nothing has been received yet, so the controller does not exist. v_max set now (3.6 km/h
  // instead of the 20 km/h of the config) is used when the controller is created.
  NodeHarness harness(default_course);

  const auto result =
    harness.node().set_parameter(rclcpp::Parameter("v_max", one_meter_per_second_in_kmh));
  const std::optional<float> max_speed = max_speed_of_driving_commands(harness, n_checked_commands);

  EXPECT_TRUE(result.successful);
  ASSERT_TRUE(max_speed.has_value()) << "no commands within " << timeout.count() << " s";
  EXPECT_LE(*max_speed, one_meter_per_second_with_tolerance);
}

TEST_F(MpcControllerNodeTest, RequestWithOneInvalidParameterChangesNothing)
{
  // v_max = 3.6 km/h is valid, but it comes in one request with a negative ay_max. The request is
  // rejected as a whole: the controller keeps the v_max of the config (20 km/h), with which the
  // velocity command goes above 1 m/s.
  NodeHarness harness(default_course);
  ASSERT_TRUE(harness.spin_until(is_above_one_meter_per_second));
  const double negative_ay_max = -1.0;

  const auto result = harness.node().set_parameters_atomically(
    {rclcpp::Parameter("v_max", one_meter_per_second_in_kmh),
     rclcpp::Parameter("ay_max", negative_ay_max)});
  const std::optional<float> max_speed = max_speed_of_driving_commands(harness, n_checked_commands);

  EXPECT_FALSE(result.successful);
  EXPECT_DOUBLE_EQ(harness.node().get_parameter("v_max").as_double(), 20.0);
  EXPECT_DOUBLE_EQ(harness.node().get_parameter("ay_max").as_double(), 6.5);
  ASSERT_TRUE(max_speed.has_value()) << "no commands within " << timeout.count() << " s";
  EXPECT_GT(*max_speed, 1.1F);
}

TEST_F(MpcControllerNodeTest, InvalidTuningParameterAtStartupStopsTheNode)
{
  const std::vector<rclcpp::Parameter> negative_v_max{rclcpp::Parameter("v_max", -1.0)};

  EXPECT_THROW(NodeHarness(default_course, negative_v_max), std::invalid_argument);
}

TEST_F(MpcControllerNodeTest, StopRequestStopsAndControlModeRequestResumes)
{
  // After a stop request the velocity command decreases to 0 (with a_min, in a few seconds); a
  // control mode request makes the node drive again.
  NodeHarness harness(default_course);
  ASSERT_TRUE(harness.spin_until(is_driving));

  const bool stopped =
    harness.spin_until(is_stopped, [&harness]() { harness.publish_stop_request(); });
  const bool resumed =
    harness.spin_until(is_driving, [&harness]() { harness.publish_control_mode_request(); });

  EXPECT_TRUE(stopped);
  EXPECT_TRUE(resumed);
}

TEST_F(MpcControllerNodeTest, StartsWithObstacleAvoidanceAndV2xReceivedBeforeInputs)
{
  // The V2X messages received before the controller exists are kept and given to it when it is
  // created. This only checks that the node starts and drives with them.
  NodeHarness harness(default_course, {rclcpp::Parameter("use_obstacle_avoidance", true)});
  const int cycles_before_inputs = 5;
  harness.spin_before_inputs(
    [&harness]() { harness.publish_v2x_vehicle_far_from_path(); }, cycles_before_inputs);

  EXPECT_TRUE(harness.spin_until(is_driving));
}

TEST_F(MpcControllerNodeTest, TuningParametersAreDeclaredWithConfigValues)
{
  // The values of config/config.yaml (v_max 20 km/h, ...). wp_id_offset is an integer parameter.
  NodeHarness harness(default_course);
  rclcpp::Node & node = harness.node();

  EXPECT_DOUBLE_EQ(node.get_parameter("v_max").as_double(), 20.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("steering_tire_angle_gain_var").as_double(), 1.639);
  EXPECT_DOUBLE_EQ(node.get_parameter("Q0").as_double(), 3000000.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("Q1").as_double(), 90000000.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("Q2").as_double(), 100000.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("R0").as_double(), 100000.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("R1").as_double(), 100000000.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("QN0").as_double(), 1000000.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("QN1").as_double(), 1000.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("QN2").as_double(), 10000.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("ay_max").as_double(), 6.5);
  EXPECT_DOUBLE_EQ(node.get_parameter("accel_low_pass_gain").as_double(), 1.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("steer_low_pass_gain").as_double(), 1.0);
  EXPECT_EQ(node.get_parameter("wp_id_offset").as_int(), 2);
}

// A config in which every tuning parameter has a value different from the others, so that a
// parameter declared with the value of another one is detected.
MpcControllerConfig make_config_with_distinct_tuning()
{
  MpcControllerConfig config;
  config.v_max_kmh = 10.5;
  config.steering_tire_angle_gain_var = 1.1;
  config.q = {0.01, 0.02, 0.03};
  config.r = {0.04, 0.05};
  config.qn = {0.06, 0.07, 0.08};
  config.ay_max = 3.3;
  config.accel_low_pass_gain = 0.4;
  config.steer_low_pass_gain = 0.6;
  config.wp_id_offset = 7;
  return config;
}

TEST_F(MpcControllerNodeTest, EveryTuningParameterIsDeclaredWithItsConfigValue)
{
  MpcControllerConfig config = make_config_with_distinct_tuning();
  rclcpp::Node node("tuning_test");

  declare_tuning_parameters(node, config);

  EXPECT_DOUBLE_EQ(node.get_parameter("v_max").as_double(), 10.5);
  EXPECT_DOUBLE_EQ(node.get_parameter("steering_tire_angle_gain_var").as_double(), 1.1);
  EXPECT_DOUBLE_EQ(node.get_parameter("Q0").as_double(), 0.01);
  EXPECT_DOUBLE_EQ(node.get_parameter("Q1").as_double(), 0.02);
  EXPECT_DOUBLE_EQ(node.get_parameter("Q2").as_double(), 0.03);
  EXPECT_DOUBLE_EQ(node.get_parameter("R0").as_double(), 0.04);
  EXPECT_DOUBLE_EQ(node.get_parameter("R1").as_double(), 0.05);
  EXPECT_DOUBLE_EQ(node.get_parameter("QN0").as_double(), 0.06);
  EXPECT_DOUBLE_EQ(node.get_parameter("QN1").as_double(), 0.07);
  EXPECT_DOUBLE_EQ(node.get_parameter("QN2").as_double(), 0.08);
  EXPECT_DOUBLE_EQ(node.get_parameter("ay_max").as_double(), 3.3);
  EXPECT_DOUBLE_EQ(node.get_parameter("accel_low_pass_gain").as_double(), 0.4);
  EXPECT_DOUBLE_EQ(node.get_parameter("steer_low_pass_gain").as_double(), 0.6);
  EXPECT_EQ(node.get_parameter("wp_id_offset").as_int(), 7);
}

TEST_F(MpcControllerNodeTest, StartupValueOfEveryTuningParameterIsWrittenToConfig)
{
  // The values given at startup (as with <param> in a launch file) replace those of the config,
  // which the controller is created from.
  MpcControllerConfig config = make_config_with_distinct_tuning();
  const std::vector<rclcpp::Parameter> startup_values{
    {"v_max", 20.5},
    {"steering_tire_angle_gain_var", 2.1},
    {"Q0", 1.01},
    {"Q1", 1.02},
    {"Q2", 1.03},
    {"R0", 1.04},
    {"R1", 1.05},
    {"QN0", 1.06},
    {"QN1", 1.07},
    {"QN2", 1.08},
    {"ay_max", 4.3},
    {"accel_low_pass_gain", 0.5},
    {"steer_low_pass_gain", 0.7},
    {"wp_id_offset", 8}};
  rclcpp::Node node("tuning_test", rclcpp::NodeOptions().parameter_overrides(startup_values));

  declare_tuning_parameters(node, config);

  EXPECT_DOUBLE_EQ(config.v_max_kmh, 20.5);
  EXPECT_DOUBLE_EQ(config.steering_tire_angle_gain_var, 2.1);
  EXPECT_DOUBLE_EQ(config.q[0], 1.01);
  EXPECT_DOUBLE_EQ(config.q[1], 1.02);
  EXPECT_DOUBLE_EQ(config.q[2], 1.03);
  EXPECT_DOUBLE_EQ(config.r[0], 1.04);
  EXPECT_DOUBLE_EQ(config.r[1], 1.05);
  EXPECT_DOUBLE_EQ(config.qn[0], 1.06);
  EXPECT_DOUBLE_EQ(config.qn[1], 1.07);
  EXPECT_DOUBLE_EQ(config.qn[2], 1.08);
  EXPECT_DOUBLE_EQ(config.ay_max, 4.3);
  EXPECT_DOUBLE_EQ(config.accel_low_pass_gain, 0.5);
  EXPECT_DOUBLE_EQ(config.steer_low_pass_gain, 0.7);
  EXPECT_EQ(config.wp_id_offset, 8);
}

TEST_F(MpcControllerNodeTest, ValueOfAnotherTypeIsRejected)
{
  // v_max is a double parameter; ROS 2 rejects an integer before the node reads the value.
  NodeHarness harness(default_course);
  const int integer_value = 30;

  const auto actual = harness.node().set_parameter(rclcpp::Parameter("v_max", integer_value));

  EXPECT_FALSE(actual.successful);
  EXPECT_DOUBLE_EQ(harness.node().get_parameter("v_max").as_double(), 20.0);
}

TEST(IsStaleTest, StampNewerThanTheTimeoutIsFresh)
{
  const rclcpp::Time now(100, 0, RCL_ROS_TIME);
  EXPECT_FALSE(is_stale(rclcpp::Time(95, 0, RCL_ROS_TIME), now, 10.0));
}

TEST(IsStaleTest, StampExactlyAtTheTimeoutIsFresh)
{
  const rclcpp::Time now(100, 0, RCL_ROS_TIME);
  EXPECT_FALSE(is_stale(rclcpp::Time(90, 0, RCL_ROS_TIME), now, 10.0));
}

TEST(IsStaleTest, StampOlderThanTheTimeoutIsStale)
{
  const rclcpp::Time now(100, 0, RCL_ROS_TIME);
  EXPECT_TRUE(is_stale(rclcpp::Time(89, 500000000, RCL_ROS_TIME), now, 10.0));
}

TEST(IsStaleTest, StampAheadOfNowIsFresh)
{
  const rclcpp::Time now(100, 0, RCL_ROS_TIME);
  EXPECT_FALSE(is_stale(rclcpp::Time(130, 0, RCL_ROS_TIME), now, 10.0));
}
}  // namespace
}  // namespace multi_purpose_mpc_ros
