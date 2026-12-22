#include "v2x_vehicle_tracker.hpp"

#include <cmath>
#include <sstream>

namespace multi_purpose_mpc_ros
{
namespace
{
std::string format_double(const double v)
{
  std::ostringstream ss;
  ss << v;
  return ss.str();
}
}  // namespace

V2xVehicleTracker::V2xVehicleTracker(
  const double v_max_safety, const double position_jump_threshold)
: v_max_safety_(v_max_safety), position_jump_threshold_(position_jump_threshold)
{
}

std::vector<LogMessage> V2xVehicleTracker::update(
  const v2x_msgs::msg::V2XVehiclePositionArray & msg)
{
  std::vector<LogMessage> log_messages;
  std::vector<std::string> active;
  for (const auto & vehicle : msg.vehicles) {
    const std::string & id = vehicle.vehicle_id;
    const double t = static_cast<double>(vehicle.header.stamp.sec) +
                     static_cast<double>(vehicle.header.stamp.nanosec) * 1e-9;
    const double x = vehicle.position.x;
    const double y = vehicle.position.y;
    std::deque<Sample> & buffer = samples_[id];

    // Detect a position jump against the previous sample.
    bool jumped = false;
    if (!buffer.empty()) {
      const Sample & prev = buffer.back();
      if (std::hypot(x - prev.x, y - prev.y) > position_jump_threshold_) {
        buffer.clear();
        jumped = true;
        log_messages.push_back(
          {LogMessageKind::V2xPositionJump, "V2X: position jump for vehicle '" + id + "' (>" +
                                              format_double(position_jump_threshold_) +
                                              " m) — velocity reset"});
      }
    }

    buffer.push_back(Sample{t, x, y});
    if (buffer.size() > 2) {
      buffer.pop_front();
    }

    Velocity velocity;
    if (!jumped && buffer.size() == 2) {
      const double dt = buffer[1].t - buffer[0].t;
      if (dt > 0.0) {
        const double vx = (buffer[1].x - buffer[0].x) / dt;
        const double vy = (buffer[1].y - buffer[0].y) / dt;
        if (std::hypot(vx, vy) > v_max_safety_) {
          log_messages.push_back(
            {LogMessageKind::V2xVelocityTooHigh, "V2X: velocity for vehicle '" + id + "' exceeds " +
                                                   format_double(v_max_safety_) +
                                                   " m/s — clamped to zero"});
        } else {
          velocity = Velocity{vx, vy};
        }
      }
    }
    velocities_[id] = velocity;
    active.push_back(id);
  }
  active_ = std::move(active);
  return log_messages;
}

std::vector<std::pair<std::string, std::vector<Point2d>>> V2xVehicleTracker::predict_all(
  const std::vector<double> & prediction_times) const
{
  std::vector<std::pair<std::string, std::vector<Point2d>>> predictions;
  for (const auto & id : active_) {
    std::vector<Point2d> points;
    const auto samples = samples_.find(id);
    if (samples != samples_.end() && !samples->second.empty()) {
      const Sample & last = samples->second.back();
      const auto v = velocities_.find(id);
      const Velocity velocity = (v != velocities_.end()) ? v->second : Velocity{};
      for (const double t : prediction_times) {
        points.push_back(Point2d{last.x + velocity.vx * t, last.y + velocity.vy * t});
      }
    }
    predictions.emplace_back(id, std::move(points));
  }
  return predictions;
}

std::vector<Obstacle> predictions_to_obstacles(
  const std::vector<std::pair<std::string, std::vector<Point2d>>> & predictions,
  const double vehicle_radius)
{
  std::vector<Obstacle> obstacles;
  for (const auto & prediction : predictions) {
    for (const auto & p : prediction.second) {
      obstacles.push_back(Obstacle{p.x, p.y, vehicle_radius});
    }
  }
  return obstacles;
}

}  // namespace multi_purpose_mpc_ros
