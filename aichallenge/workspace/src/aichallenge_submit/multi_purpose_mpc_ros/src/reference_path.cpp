#include "reference_path.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr double eps = 1e-12;
// The trajectory of a circular path is taken as closed (the first point again at the end) when
// its last point is nearer than this to the first one [m].
constexpr double closed_path_tolerance = 1e-6;

// num values from start towards stop at equal steps; stop itself is not included.
// The branch for step == 0 only follows the implementation of numpy.linspace. The step is 0
// only when start and stop are equal (or differ by less than a double can divide), and then
// both branches give start, so the branch has no effect in practice.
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

// Resamples the points at the given resolution. A circular path also gets the segment from the
// last point back to the first one.
std::vector<Point2d> resample(
  std::vector<double> x, std::vector<double> y, const ReferencePathParams & params)
{
  const double gap = std::hypot(x.back() - x.front(), y.back() - y.front());
  if (params.circular && x.size() > 1 && gap < closed_path_tolerance) {
    // The copy of the first point would become a second waypoint at the same position.
    x.pop_back();
    y.pop_back();
  }
  const std::size_t n = x.size();
  const std::size_t n_segments = params.circular ? n : n - 1;
  std::vector<Point2d> points;
  for (std::size_t i = 0; i < n_segments; ++i) {
    const std::size_t next = (i + 1) % n;
    const double dx = x[next] - x[i];
    const double dy = y[next] - y[i];
    const int n_wp =
      std::max(1, static_cast<int>(std::sqrt(dx * dx + dy * dy) / params.resolution));
    const std::vector<double> sx = linspace_without_endpoint(x[i], x[next], n_wp);
    const std::vector<double> sy = linspace_without_endpoint(y[i], y[next], n_wp);
    for (int k = 0; k < n_wp; ++k) {
      points.push_back(Point2d{sx[static_cast<std::size_t>(k)], sy[static_cast<std::size_t>(k)]});
    }
  }
  if (!params.circular) {
    points.push_back(Point2d{x.back(), y.back()});
  }
  return points;
}

// Moving average over 2 * smoothing_distance + 1 points. An open path loses smoothing_distance
// points at each end; the window of a circular path wraps around, so no point is lost.
std::vector<Point2d> smooth(const std::vector<Point2d> & points, const ReferencePathParams & params)
{
  const int n = static_cast<int>(points.size());
  const int sd = params.smoothing_distance;
  const int first = params.circular ? 0 : sd;
  const int last = params.circular ? n : n - sd;
  std::vector<Point2d> smoothed;
  for (int id = first; id < last; ++id) {
    Point2d sum{0.0, 0.0};
    for (int k = -sd; k <= sd; ++k) {
      const Point2d & p = points[static_cast<std::size_t>(positive_mod(id + k, n))];
      sum.x += p.x;
      sum.y += p.y;
    }
    smoothed.push_back(Point2d{sum.x / (2 * sd + 1), sum.y / (2 * sd + 1)});
  }
  return smoothed;
}

// Makes the waypoints (position, direction and curvature) from the points. An open path has no
// point after the last one, which only gives the direction, and no point before the first one,
// which has zero curvature. The points of a circular path wrap around, so every point is a
// waypoint with a curvature.
std::vector<Waypoint> construct_waypoints(const std::vector<Point2d> & points, const bool circular)
{
  const int n = static_cast<int>(points.size());
  std::vector<Waypoint> waypoints;
  for (int id = 0; id < (circular ? n : n - 1); ++id) {
    const Point2d & current = points[static_cast<std::size_t>(id)];
    const Point2d & next = points[static_cast<std::size_t>((id + 1) % n)];
    const double dx_ahead = next.x - current.x;
    const double dy_ahead = next.y - current.y;
    const double psi = std::atan2(dy_ahead, dx_ahead);
    const double dist_ahead = std::sqrt(dx_ahead * dx_ahead + dy_ahead * dy_ahead);

    double kappa = 0.0;
    if (circular || id > 0) {
      const Point2d & prev = points[static_cast<std::size_t>(positive_mod(id - 1, n))];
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

// Distance from the waypoint to the border of the road in the direction of the target cell:
// searches the lines from the waypoint to the 3x3 cells around the target cell for the first
// occupied cell. Without one, it is the distance to the searched cell nearest to the target.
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

// Measures the drivable width to the left (ub) and to the right (lb) of each waypoint on the
// map, up to max_width.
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

// Gives each waypoint the velocity of the trajectory point nearest to it.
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
  std::vector<Waypoint> waypoints =
    construct_waypoints(smooth(resample(x, y, params), params), params.circular);
  // A path with fewer than 3 waypoints is not accepted.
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
}

const Waypoint & ReferencePath::get_waypoint(int wp_id) const
{
  const int n = size();
  if (wp_id >= n) {
    wp_id = params_.circular ? positive_mod(wp_id, n) : n - 1;
  }
  if (wp_id < 0) {
    // Negative indices count from the end (-1 is the last waypoint).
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

}  // namespace multi_purpose_mpc_ros
