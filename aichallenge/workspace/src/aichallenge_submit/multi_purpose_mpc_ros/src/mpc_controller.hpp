#ifndef MPC_CONTROLLER_HPP_
#define MPC_CONTROLLER_HPP_

// One control cycle of the MPC without rclcpp::Node (core): MpcController updates the path, the
// obstacles and the state, solves and makes commands.

#include "log_message.hpp"
#include "mpc.hpp"
#include "mpc_controller_config.hpp"
#include "occupancy_grid_map.hpp"
#include "reference_path.hpp"
#include "v2x_vehicle_tracker.hpp"

#include <rclcpp/time.hpp>

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <v2x_msgs/msg/v2_x_vehicle_position_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <optional>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{

struct ControlResult
{
  // Command with the steering gain applied, and the command before the gain.
  autoware_auto_control_msgs::msg::AckermannControlCommand command;
  autoware_auto_control_msgs::msg::AckermannControlCommand command_raw;
  // Predicted path marker, set about every 0.25 s.
  std::optional<visualization_msgs::msg::MarkerArray> prediction_marker;
  bool path_rebuilt{false};
  MpcResult mpc;
  // Messages of this cycle, including those of the MPC.
  std::vector<LogMessage> log_messages;
};

struct PathRebuildResult
{
  bool rebuilt{false};
  std::optional<LogMessage> log_message;
};

// One control cycle of the MPC: updates the reference path, the obstacles and the vehicle state,
// solves the MPC and makes the commands. It does not depend on rclcpp::Node.
class MpcController
{
public:
  // Builds the reference path from the trajectory and initializes the vehicle state with the
  // odometry. Returns std::nullopt when the reference path cannot be built.
  static std::optional<MpcController> create(
    const MpcControllerConfig & config, OccupancyGridMap map,
    const autoware_auto_planning_msgs::msg::Trajectory & trajectory,
    const nav_msgs::msg::Odometry & odometry, const rclcpp::Time & stamp);

  // Computes the command. When control_enabled is false (after a stop request), the velocity
  // command is decreased with a_min. When the command is NaN or infinite (e.g. from a NaN in the
  // odometry), a stop command is returned instead, with a log message.
  ControlResult run(
    const nav_msgs::msg::Odometry & odometry,
    const autoware_auto_planning_msgs::msg::Trajectory & trajectory, const rclcpp::Time & stamp,
    bool control_enabled);

  // Updates the V2X obstacles used from the next cycle. Returns log messages of the tracker.
  std::vector<LogMessage> update_v2x(const v2x_msgs::msg::V2XVehiclePositionArray & msg);

  // Replaces the config with one whose tuning parameters (v_max, Q0, ...; the parameters that
  // MpcControllerNode declares) have new values. The other values must be the same as before.
  void update_tuning(const MpcControllerConfig & config);

  // Reference path marker in the frame of the trajectory.
  visualization_msgs::msg::MarkerArray create_reference_path_marker() const;

private:
  MpcController(
    const MpcControllerConfig & config, OccupancyGridMap map, ReferencePath path,
    std::string frame_id, const rclcpp::Time & stamp);

  // Velocity, steering and acceleration commands before the steering gain.
  struct Command
  {
    double speed{0.0};         // [m/s]
    double steering{0.0};      // steering tire angle [rad]
    double acceleration{0.0};  // [m/s^2]
  };

  // Commands made from the output of the MPC, with a log message when they had to be replaced.
  struct ShapedCommand
  {
    Command command;
    std::optional<LogMessage> log_message;
  };

  // Makes the commands from the output of the MPC: the deceleration after a stop request, the
  // acceleration from the velocity error and the low-pass filters. When a command is NaN or
  // infinite, they are replaced with a stop command (velocity 0, a_min and the steering of the
  // previous cycle) and a log message is returned. Keeps the commands for the next cycle.
  ShapedCommand shape_command(
    const MpcResult & mpc_result, double vehicle_speed, double dt, bool control_enabled);
  // Rebuilds the reference path from the latest trajectory. Returns false with a log message
  // when the reference path cannot be built.
  PathRebuildResult rebuild_reference_path(
    const autoware_auto_planning_msgs::msg::Trajectory & trajectory);
  void set_vehicle_pose(const Pose2d & pose);
  void redraw_obstacles();
  std::vector<Obstacle> filter_obstacles_to_corridor(const std::vector<Obstacle> & obstacles) const;

  MpcControllerConfig config_;
  OccupancyGridMap map_;
  ReferencePath path_;
  // Frame of the trajectory the reference path is built from, used for the markers.
  std::string frame_id_;
  VehicleState state_;
  Mpc mpc_;
  V2xVehicleTracker v2x_tracker_;
  // Times from now [s] at which the positions of the V2X vehicles are predicted.
  std::vector<double> v2x_prediction_times_;
  std::vector<Obstacle> dynamic_obstacles_;
  bool obstacles_updated_{false};

  // Number of control cycles run so far.
  int cycle_count_{0};
  // Commands of the previous cycle (before the steering gain).
  double last_speed_{0.0};
  double last_steering_{0.0};
  double last_acceleration_{0.0};
  // Time of the previous cycle.
  rclcpp::Time last_time_;
};

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_CONTROLLER_HPP_
