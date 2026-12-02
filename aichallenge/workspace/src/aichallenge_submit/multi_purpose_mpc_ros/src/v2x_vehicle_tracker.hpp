#ifndef V2X_VEHICLE_TRACKER_HPP_
#define V2X_VEHICLE_TRACKER_HPP_

// Tracker of the V2X vehicles (core): velocity from the latest two samples and constant-velocity
// predictions, turned into obstacles.

#include "geometry.hpp"
#include "log_message.hpp"
#include "occupancy_grid_map.hpp"

#include <v2x_msgs/msg/v2_x_vehicle_position_array.hpp>

#include <deque>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros
{

// Velocity of each V2X vehicle from its latest two samples, and constant-velocity predictions
// (V2XVehicleTracker in Python).
class V2xVehicleTracker
{
public:
  V2xVehicleTracker(double v_max_safety, double position_jump_threshold);

  // Returns log messages (position jump, too high velocity).
  std::vector<LogMessage> update(const v2x_msgs::msg::V2XVehiclePositionArray & msg);

  // Predicted positions at the given times for the vehicles in the latest message, in the order
  // of the message.
  std::vector<std::pair<std::string, std::vector<Point2d>>> predict_all(
    const std::vector<double> & t_samples) const;

private:
  struct Sample
  {
    double t{0.0};
    double x{0.0};
    double y{0.0};
  };
  struct Velocity
  {
    double vx{0.0};
    double vy{0.0};
  };

  double v_max_safety_;
  double position_jump_threshold_;
  std::map<std::string, std::deque<Sample>> samples_;
  std::map<std::string, Velocity> velocities_;
  std::vector<std::string> active_;
};

std::vector<Obstacle> predictions_to_obstacles(
  const std::vector<std::pair<std::string, std::vector<Point2d>>> & predictions,
  double vehicle_radius);

}  // namespace multi_purpose_mpc_ros

#endif  // V2X_VEHICLE_TRACKER_HPP_
