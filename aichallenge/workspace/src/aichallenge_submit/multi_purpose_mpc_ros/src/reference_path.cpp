#include "reference_path.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr double eps = 1e-12;

// Same as np.linspace(start, stop, num, endpoint=False).
std::vector<double> linspace_without_endpoint(const double start, const double stop, const int num)
{
  std::vector<double> values(static_cast<std::size_t>(num));
  const double step = (stop - start) / num;
  for (int i = 0; i < num; ++i) {
    if (step == 0.0) {
      values[static_cast<std::size_t>(i)] = (static_cast<double>(i) / num) * (stop - start) + start;
    } else {
      values[static_cast<std::size_t>(i)] = static_cast<double>(i) * step + start;
    }
  }
  return values;
}

// Resamples the points at the given resolution and smooths them with a moving average
// (ReferencePath._construct_path in Python, before the waypoints are created).
std::vector<Point2d> resample_and_smooth(
  std::vector<double> x, std::vector<double> y, const ReferencePathParams & params)
{
  const std::size_t sd = static_cast<std::size_t>(params.smoothing_distance);
  if (params.circular) {
    // Append the first points so that there is no gap between the start and the end.
    const std::size_t n_append = std::min(sd * 3, x.size());
    x.insert(x.end(), x.begin(), x.begin() + static_cast<std::ptrdiff_t>(n_append));
    y.insert(y.end(), y.begin(), y.begin() + static_cast<std::ptrdiff_t>(n_append));
  }

  std::vector<double> rx;
  std::vector<double> ry;
  for (std::size_t i = 0; i + 1 < x.size(); ++i) {
    const double dx = x[i + 1] - x[i];
    const double dy = y[i + 1] - y[i];
    const int n_wp =
      std::max(1, static_cast<int>(std::sqrt(dx * dx + dy * dy) / params.resolution));
    const std::vector<double> sx = linspace_without_endpoint(x[i], x[i + 1], n_wp);
    const std::vector<double> sy = linspace_without_endpoint(y[i], y[i + 1], n_wp);
    rx.insert(rx.end(), sx.begin(), sx.end());
    ry.insert(ry.end(), sy.begin(), sy.end());
  }
  rx.push_back(x.back());
  ry.push_back(y.back());

  std::vector<Point2d> smoothed;
  const std::size_t window = 2 * sd + 1;
  for (std::size_t id = sd; id + sd < rx.size(); ++id) {
    const auto begin = static_cast<std::ptrdiff_t>(id - sd);
    const auto end = begin + static_cast<std::ptrdiff_t>(window);
    const double mx = std::accumulate(rx.begin() + begin, rx.begin() + end, 0.0) / window;
    const double my = std::accumulate(ry.begin() + begin, ry.begin() + end, 0.0) / window;
    smoothed.push_back(Point2d{mx, my});
  }
  return smoothed;
}

// ReferencePath._construct_waypoints in Python. The last point only gives the direction.
std::vector<Waypoint> construct_waypoints(const std::vector<Point2d> & points)
{
  std::vector<Waypoint> waypoints;
  for (std::size_t id = 0; id + 1 < points.size(); ++id) {
    const Point2d & current = points[id];
    const Point2d & next = points[id + 1];
    const double dx_ahead = next.x - current.x;
    const double dy_ahead = next.y - current.y;
    const double psi = std::atan2(dy_ahead, dx_ahead);
    const double dist_ahead = std::sqrt(dx_ahead * dx_ahead + dy_ahead * dy_ahead);

    double kappa = 0.0;
    if (id > 0) {
      const Point2d & prev = points[id - 1];
      const double angle_behind = std::atan2(current.y - prev.y, current.x - prev.x);
      const double angle_dif = normalize_angle(psi - angle_behind);
      kappa = angle_dif / (dist_ahead + eps);
    }
    Waypoint wp;
    wp.x = current.x;
    wp.y = current.y;
    wp.psi = psi;
    wp.kappa = kappa;
    waypoints.push_back(wp);
  }
  return waypoints;
}

struct BorderSearchResult
{
  double width{0.0};
  Point2d cell;
};

// ReferencePath._get_min_width in Python: searches the 3x3 cells around the target cell for the
// nearest occupied cell on the line from the waypoint.
BorderSearchResult get_min_width(
  const OccupancyGridMap & map, const Point2d & wp_world, const Cell & wp_cell, const Cell & target,
  const double max_width)
{
  BorderSearchResult result{max_width, Point2d{}};
  std::vector<int> path_x;
  std::vector<int> path_y;
  for (int i = -1; i <= 1; ++i) {
    for (int j = -1; j <= 1; ++j) {
      const int t_xi = std::clamp(target.x + i, 0, map.width() - 1);
      const int t_yj = std::clamp(target.y + j, 0, map.height() - 1);
      const LinePixels line = draw_line_aa(wp_cell.x, wp_cell.y, t_xi, t_yj);
      for (std::size_t k = 0; k < line.rr.size(); ++k) {
        if (!map.is_free(line.rr[k], line.cc[k])) {
          result.cell = map.map_to_world(line.rr[k], line.cc[k]);
          result.width = std::hypot(wp_world.x - result.cell.x, wp_world.y - result.cell.y);
          return result;
        }
      }
      path_x.insert(path_x.end(), line.rr.begin(), line.rr.end());
      path_y.insert(path_y.end(), line.cc.begin(), line.cc.end());
    }
  }
  // No obstacle: the farthest free cell, i.e. the one nearest to the target cell.
  std::size_t min_index = 0;
  double min_distance = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < path_x.size(); ++k) {
    const double d = std::hypot(
      static_cast<double>(path_x[k] - target.x), static_cast<double>(path_y[k] - target.y));
    if (d < min_distance) {
      min_distance = d;
      min_index = k;
    }
  }
  result.cell = map.map_to_world(path_x[min_index], path_y[min_index]);
  result.width = std::hypot(wp_world.x - result.cell.x, wp_world.y - result.cell.y);
  return result;
}

// ReferencePath._compute_width in Python.
void compute_width(
  const OccupancyGridMap & map, std::vector<Waypoint> & waypoints, const double max_width)
{
  for (auto & wp : waypoints) {
    const double left_angle = normalize_angle(wp.psi + pi / 2);
    const double right_angle = normalize_angle(wp.psi - pi / 2);
    const Cell wp_cell = map.world_to_map(wp.x, wp.y);
    const Point2d wp_world = map.map_to_world(wp_cell.x, wp_cell.y);

    const Cell left_target = map.world_to_map(
      wp_world.x + max_width * std::cos(left_angle), wp_world.y + max_width * std::sin(left_angle));
    const BorderSearchResult left = get_min_width(map, wp_world, wp_cell, left_target, max_width);
    const Cell right_target = map.world_to_map(
      wp_world.x + max_width * std::cos(right_angle),
      wp_world.y + max_width * std::sin(right_angle));
    const BorderSearchResult right = get_min_width(map, wp_world, wp_cell, right_target, max_width);

    wp.ub = left.width;
    wp.lb = -1 * right.width;
    wp.left_border_cell = left.cell;
    wp.right_border_cell = right.cell;
  }
}

// MPCController._assign_velocity_from_trajectory in Python: the velocity of the nearest
// trajectory point.
void assign_velocity(
  std::vector<Waypoint> & waypoints, const std::vector<double> & x, const std::vector<double> & y,
  const std::vector<double> & v)
{
  for (auto & wp : waypoints) {
    std::size_t nearest = 0;
    double min_d2 = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < x.size(); ++i) {
      const double dx = x[i] - wp.x;
      const double dy = y[i] - wp.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < min_d2) {
        min_d2 = d2;
        nearest = i;
      }
    }
    wp.v_ref = v[nearest];
  }
}
}  // namespace

std::optional<ReferencePath> ReferencePath::create(
  const OccupancyGridMap & map, const std::vector<double> & x, const std::vector<double> & y,
  const std::vector<double> & v, const ReferencePathParams & params)
{
  if (x.empty() || x.size() != y.size() || x.size() != v.size()) {
    return std::nullopt;
  }
  std::vector<Waypoint> waypoints = construct_waypoints(resample_and_smooth(x, y, params));
  // compute_speed_profile() in Python fails for fewer than 3 waypoints. The speed profile itself
  // is not ported because it is always overwritten by the trajectory velocity.
  if (waypoints.size() < 3) {
    return std::nullopt;
  }
  compute_width(map, waypoints, params.max_width);
  assign_velocity(waypoints, x, y, v);
  return ReferencePath(std::move(waypoints), params);
}

ReferencePath::ReferencePath(std::vector<Waypoint> waypoints, const ReferencePathParams & params)
: waypoints_(std::move(waypoints)), params_(params)
{
  segment_lengths_.assign(1, 0.0);
  for (std::size_t i = 0; i + 1 < waypoints_.size(); ++i) {
    const double dx = waypoints_[i + 1].x - waypoints_[i].x;
    const double dy = waypoints_[i + 1].y - waypoints_[i].y;
    segment_lengths_.push_back(std::pow(dx * dx + dy * dy, 0.5));
  }
  cumulative_lengths_.resize(segment_lengths_.size());
  double sum = 0.0;
  for (std::size_t i = 0; i < segment_lengths_.size(); ++i) {
    sum = (i == 0) ? segment_lengths_[0] : sum + segment_lengths_[i];
    cumulative_lengths_[i] = sum;
  }
}

const Waypoint & ReferencePath::get_waypoint(int wp_id) const
{
  const int n = size();
  if (wp_id >= n) {
    wp_id = params_.circular ? positive_mod(wp_id, n) : n - 1;
  }
  if (wp_id < 0) {
    // Negative indices count from the end, as Python lists do.
    wp_id += n;
  }
  return waypoints_.at(static_cast<std::size_t>(wp_id));
}

int find_closest_waypoint(const ReferencePath & path, const double x, const double y)
{
  int closest = 0;
  double min_distance = std::numeric_limits<double>::infinity();
  const auto & waypoints = path.waypoints();
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const double dx = waypoints[i].x - x;
    const double dy = waypoints[i].y - y;
    const double distance = std::sqrt(dx * dx + dy * dy);
    if (distance < min_distance) {
      min_distance = distance;
      closest = static_cast<int>(i);
    }
  }
  return closest;
}

PathPosition locate_on_path(const ReferencePath & path, const Pose2d & pose)
{
  PathPosition position;
  position.wp_id = find_closest_waypoint(path, pose.x, pose.y);
  position.s = path.cumulative_lengths().at(static_cast<std::size_t>(position.wp_id));
  return position;
}

int find_current_waypoint(const ReferencePath & path, const double s)
{
  const std::vector<double> & length_cum = path.cumulative_lengths();
  const int n = static_cast<int>(length_cum.size());
  int next_wp_id = n;
  for (int i = 0; i < n; ++i) {
    if (length_cum[static_cast<std::size_t>(i)] > s) {
      next_wp_id = i;
      break;
    }
  }
  if (next_wp_id == n) {
    return n - 1;
  }
  const int prev_wp_id = next_wp_id - 1;
  // A negative index counts from the end, as in Python.
  const double s_next = length_cum[static_cast<std::size_t>(next_wp_id)];
  const double s_prev = length_cum[static_cast<std::size_t>(prev_wp_id < 0 ? n - 1 : prev_wp_id)];
  return (std::abs(s - s_next) < std::abs(s - s_prev)) ? next_wp_id : prev_wp_id;
}

}  // namespace multi_purpose_mpc_ros
