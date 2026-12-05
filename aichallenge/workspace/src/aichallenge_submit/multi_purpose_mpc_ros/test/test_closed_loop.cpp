// Closed loop of Mpc and a simple vehicle model: the commands of the MPC drive a kinematic
// bicycle model, whose pose is the input of the next cycle. Checks that the MPC as a whole brings
// the vehicle to the reference path and keeps it there.

#include "mpc.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::circle_radius;
using test::make_band_map;
using test::make_circle_path;
using test::make_open_map;
using test::make_straight_path;
using test::path_y;
using test::waypoint_x;

constexpr double control_period = 0.025;  // 40 Hz
constexpr double wheel_base = 1.087;

// Same weights and limits as config/config.yaml, with a horizon of 10 waypoints.
MpcParams make_params()
{
  MpcParams p;
  p.horizon = 10;
  p.qp.q = {3000000.0, 90000000.0, 100000.0};
  p.qp.r = {100000.0, 100000000.0};
  p.qp.qn = {1000000.0, 1000.0, 10000.0};
  p.qp.v_max = 20.0 / 3.6;
  p.qp.kappa_max = std::tan(32.0 * pi / 180.0) / wheel_base;
  p.qp.ay_max = 6.5;
  p.qp.max_steering_rate = 0.35 / 1.639;
  p.qp.use_max_kappa_pred = true;
  p.wp_id_offset = 0;
  p.use_obstacle_avoidance = false;
  p.wheel_base = wheel_base;
  p.vehicle_width = 1.0;
  p.control_period = control_period;
  return p;
}

// Kinematic bicycle model for one control period: the vehicle moves at the velocity command with
// the steering command, without delay.
Pose2d drive(const Pose2d & pose, const double v, const double steering)
{
  return Pose2d{
    pose.x + v * std::cos(pose.psi) * control_period,
    pose.y + v * std::sin(pose.psi) * control_period,
    pose.psi + v * std::tan(steering) / wheel_base * control_period};
}

// Runs the closed loop and returns the pose after each cycle. Every cycle must be solved.
std::vector<Pose2d> run_closed_loop(
  const ReferencePath & path, const OccupancyGridMap & map, const Pose2d & initial_pose,
  const int cycles)
{
  Mpc mpc(make_params());
  std::vector<Pose2d> poses;
  Pose2d pose = initial_pose;
  for (int cycle = 0; cycle < cycles; ++cycle) {
    VehicleState state;
    state.pose = pose;
    state.wp_id = find_closest_waypoint(path, pose.x, pose.y);
    const MpcResult result = mpc.compute_control(path, map, state);
    EXPECT_TRUE(result.solved) << "cycle " << cycle;
    pose = drive(pose, result.v, result.steering);
    poses.push_back(pose);
  }
  return poses;
}

TEST(ClosedLoop, VehicleBesideStraightPathApproachesPath)
{
  // The vehicle starts 0.5 m to the left of the path and drives about 6 m in 3 s. The weight of
  // the heading error is 30 times that of the lateral error, so it returns slowly: the lateral
  // error never grows and is below 70 % of the initial one at the end.
  const OccupancyGridMap map = make_band_map();
  const ReferencePath path = *make_straight_path(map);
  const double initial_error = 0.5;
  const Pose2d beside_path{waypoint_x(1), path_y + initial_error, 0.0};
  const int cycles = 120;

  const std::vector<Pose2d> poses = run_closed_loop(path, map, beside_path, cycles);

  double previous_error = initial_error;
  for (const Pose2d & pose : poses) {
    const double error = pose.y - path_y;
    EXPECT_LE(error, previous_error + 1e-6);
    previous_error = error;
  }
  EXPECT_LT(poses.back().y - path_y, 0.7 * initial_error);
  EXPECT_GT(poses.back().y - path_y, 0.0);
}

TEST(ClosedLoop, VehicleOnCircularPathKeepsLapping)
{
  // The vehicle starts on the circle (radius 0.992 x 5 m after the smoothing) and drives for 40 s.
  // It laps more than twice, so the horizon crosses the seam of the circular path many times.
  // With these weights it drives about 0.3 m to the inside of the curve and stays there. (This
  // offset changes with the weight of the heading error Q[1] and hardly with that of the time
  // Q[2]; why is not known.)
  const OccupancyGridMap map = make_open_map();
  const ReferencePath path = *make_circle_path(map);
  const Waypoint & start = path.get_waypoint(0);
  const Pose2d on_path{start.x, start.y, start.psi};
  const Point2d center{10.0, 10.0};
  const double path_radius = 0.992 * circle_radius;
  const double max_deviation = 0.8;
  const double two_laps = 4.0 * pi;
  const int cycles = 1600;

  const std::vector<Pose2d> poses = run_closed_loop(path, map, on_path, cycles);

  double travelled_angle = 0.0;
  double previous_angle = std::atan2(on_path.y - center.y, on_path.x - center.x);
  for (const Pose2d & pose : poses) {
    const double radius = std::hypot(pose.x - center.x, pose.y - center.y);
    EXPECT_NEAR(radius, path_radius, max_deviation);
    const double angle = std::atan2(pose.y - center.y, pose.x - center.x);
    travelled_angle += normalize_angle(angle - previous_angle);
    previous_angle = angle;
  }
  EXPECT_GT(travelled_angle, two_laps);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
