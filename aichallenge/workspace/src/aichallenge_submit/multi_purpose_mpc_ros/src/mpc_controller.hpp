#ifndef MPC_CONTROLLER_HPP_
#define MPC_CONTROLLER_HPP_

// One control cycle of the MPC without rclcpp::Node (core): config, run-time tuning and
// MpcController, which updates the path, the obstacles and the state, solves and makes commands.

#include "log_message.hpp"
#include "mpc_solver.hpp"
#include "occupancy_grid_map.hpp"
#include "reference_path.hpp"
#include "spatial_bicycle_model.hpp"
#include "v2x_vehicle_tracker.hpp"

#include <rclcpp/time.hpp>

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <v2x_msgs/msg/v2_x_vehicle_position_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{

// All the keys of config.yaml used by the controller.
struct MpcControllerConfig
{
  ReferencePathParams reference_path;
  double wheel_base{0.0};     // bicycle_model.length [m]
  double vehicle_width{0.0};  // bicycle_model.width [m]

  int horizon{20};
  std::array<double, n_states> q{};
  std::array<double, n_inputs> r{};
  std::array<double, n_states> qn{};
  double v_max_kmh{0.0};
  double a_min{0.0};
  double a_max{0.0};
  double ay_max{0.0};
  double delta_max_deg{0.0};
  double steer_rate_max{0.0};
  double control_rate{40.0};
  double steering_tire_angle_gain_var{1.0};
  double accel_low_pass_gain{1.0};
  double steer_low_pass_gain{1.0};
  int wp_id_offset{0};
  bool use_max_kappa_pred{true};

  double vehicle_radius{0.5};
  double v_max_safety{30.0};
  double position_jump_threshold{5.0};

  bool use_obstacle_avoidance{false};
};

// Parameters that can be changed at run time. Only the set values are applied, in the same way as
// the parameter callback of the Python implementation.
struct TuningUpdate
{
  std::optional<double> v_max_kmh;
  std::optional<double> steering_tire_angle_gain_var;
  std::array<std::optional<double>, n_states> q;
  std::array<std::optional<double>, n_inputs> r;
  std::array<std::optional<double>, n_states> qn;
  std::optional<double> ay_max;
  std::optional<double> accel_low_pass_gain;
  std::optional<double> steer_low_pass_gain;
  std::optional<int> wp_id_offset;
};

// Reason why the update cannot be used (e.g. a negative v_max), or std::nullopt when every set
// value is valid.
std::optional<std::string> find_invalid_tuning(const TuningUpdate & update);

// Writes the set values of the update into the config (v_max stays in km/h), so that a controller
// created from the config uses them.
void apply_tuning(MpcControllerConfig & config, const TuningUpdate & update);

struct ControlResult
{
  // Command with the steering gain applied, and the command before the gain.
  autoware_auto_control_msgs::msg::AckermannControlCommand command;
  autoware_auto_control_msgs::msg::AckermannControlCommand command_raw;
  // Predicted path marker, set about every 0.25 s.
  std::optional<visualization_msgs::msg::MarkerArray> prediction_marker;
  bool path_rebuilt{false};
  MpcSolverResult solver;
  // Messages of this cycle, including those of the solver.
  std::vector<LogMessage> log_messages;
};

struct PathRebuildResult
{
  bool rebuilt{false};
  std::optional<LogMessage> log_message;
};

// One control cycle of the MPC (MPCController._control in Python) without ROS dependencies.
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
  // command is decreased with a_min.
  ControlResult run(
    const nav_msgs::msg::Odometry & odometry,
    const autoware_auto_planning_msgs::msg::Trajectory & trajectory, const rclcpp::Time & stamp,
    bool control_enabled);

  // Updates the V2X obstacles used from the next cycle. Returns log messages of the tracker.
  std::vector<LogMessage> update_v2x(const v2x_msgs::msg::V2XVehiclePositionArray & msg);

  void update_tuning(const TuningUpdate & update);

  // Reference path marker in the frame of the trajectory.
  visualization_msgs::msg::MarkerArray create_reference_path_marker() const;

private:
  MpcController(
    const MpcControllerConfig & config, OccupancyGridMap map, ReferencePath path,
    std::string frame_id, const rclcpp::Time & stamp);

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
  MpcSolver solver_;
  V2xVehicleTracker v2x_tracker_;
  std::vector<double> v2x_t_samples_;
  std::vector<Obstacle> dynamic_obstacles_;
  bool obstacles_updated_{false};

  int loop_{0};
  double last_acc_{0.0};
  std::array<double, 2> last_u_{0.0, 0.0};
  rclcpp::Time last_t_;
};

// Yaw angle from a quaternion (yaw_from_quaternion in Python).
double yaw_from_quaternion(double x, double y, double z, double w);

// Reference path built from the trajectory points (x, y and longitudinal velocity).
std::optional<ReferencePath> create_reference_path(
  const OccupancyGridMap & map, const autoware_auto_planning_msgs::msg::Trajectory & trajectory,
  const ReferencePathParams & params);

}  // namespace multi_purpose_mpc_ros

#endif  // MPC_CONTROLLER_HPP_
