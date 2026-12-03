// Integration test of MpcControllerNode: checks only the wiring (parameters, subscriptions, timer
// and publisher). The control logic is covered by the unit tests.
// Also the rejection of an invalid parameter and the unit tests of is_stale(), the input check of
// the node.

#include "mpc_controller_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using autoware_auto_control_msgs::msg::AckermannControlCommand;
using autoware_auto_planning_msgs::msg::Trajectory;
using nav_msgs::msg::Odometry;

// The node and the default course (config.yaml, the occupancy grid map of the city circuit and
// the trajectory published by simple_trajectory_generator).
const char * const config_file = "config/config.yaml";
const char * const trajectory_csv = "data/raceline_awsim_30km.csv";
constexpr auto timeout = std::chrono::seconds(10);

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

class MpcControllerNodeTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(MpcControllerNodeTest, PublishesControlCommandAfterReceivingOdometryAndTrajectory)
{
  // Arrange
  const std::string share = ament_index_cpp::get_package_share_directory("multi_purpose_mpc_ros");
  Trajectory trajectory = read_trajectory_csv(
    ament_index_cpp::get_package_share_directory("simple_trajectory_generator") + "/" +
    trajectory_csv);
  Odometry odometry = make_odometry_at_start(trajectory);

  rclcpp::NodeOptions options;
  options.parameter_overrides({{"config_path", share + "/" + config_file}});
  const auto node = std::make_shared<MpcControllerNode>(options);

  const auto io_node = std::make_shared<rclcpp::Node>("mpc_controller_node_test");
  const auto odometry_pub = io_node->create_publisher<Odometry>("/localization/kinematic_state", 1);
  const auto trajectory_pub = io_node->create_publisher<Trajectory>(
    "planning/scenario_planning/trajectory", rclcpp::QoS(1).best_effort());
  AckermannControlCommand::ConstSharedPtr received;
  const auto command_sub = io_node->create_subscription<AckermannControlCommand>(
    "/control/command/control_cmd", 1,
    [&received](const AckermannControlCommand::ConstSharedPtr msg) { received = msg; });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(io_node);

  // Act: publish the inputs until the node publishes a command.
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!received && std::chrono::steady_clock::now() < deadline) {
    // Fresh stamps, as the real inputs have (older ones are reported as stale).
    odometry.header.stamp = io_node->now();
    trajectory.header.stamp = odometry.header.stamp;
    odometry_pub->publish(odometry);
    trajectory_pub->publish(trajectory);
    executor.spin_some(std::chrono::milliseconds(50));
  }

  // Assert
  ASSERT_NE(received, nullptr) << "no control command within " << timeout.count() << " s";
  EXPECT_GT(received->longitudinal.speed, 0.0F);
}

TEST_F(MpcControllerNodeTest, RejectsInvalidTuningParameterAndKeepsCurrentValue)
{
  // Arrange
  const std::string share = ament_index_cpp::get_package_share_directory("multi_purpose_mpc_ros");
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"config_path", share + "/" + config_file}});
  const auto node = std::make_shared<MpcControllerNode>(options);
  const double expected_v_max = node->get_parameter("v_max").as_double();
  const double negative_v_max = -1.0;

  // Act
  const auto actual = node->set_parameter(rclcpp::Parameter("v_max", negative_v_max));

  // Assert
  EXPECT_FALSE(actual.successful);
  EXPECT_FALSE(actual.reason.empty());
  EXPECT_DOUBLE_EQ(node->get_parameter("v_max").as_double(), expected_v_max);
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
