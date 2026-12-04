#include "path_constraints.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr double min_segment_length = 0.1;
constexpr double collision_penalty = -1000000.0;
constexpr double smoothing_angle_threshold = 45.0 * (pi / 180.0);
constexpr int smoothing_search_horizon = 3;

// A free segment of the line across the road at a waypoint: its left and right ends, in world
// coordinates.
struct Segment
{
  Point2d left;
  Point2d right;
};

double sign(const double v)
{
  if (std::isnan(v)) {
    return v;
  }
  return static_cast<double>((v > 0.0) - (v < 0.0));
}

bool has_collision_in_line(const OccupancyGridMap & map, const Point2d & p0, const Point2d & p1)
{
  const Cell c0 = map.world_to_map(p0.x, p0.y);
  const Cell c1 = map.world_to_map(p1.x, p1.y);
  const LinePixels line = draw_line_aa(c0.x, c0.y, c1.x, c1.y);
  for (std::size_t k = 0; k < line.rr.size(); ++k) {
    if (!map.is_free(line.rr[k], line.cc[k])) {
      return true;
    }
  }
  return false;
}

bool is_obstacle_around(const OccupancyGridMap & map, const Cell & cell)
{
  for (int i = -1; i <= 1; ++i) {
    for (int j = -1; j <= 1; ++j) {
      const int x = std::clamp(cell.x + i, 0, map.width() - 1);
      const int y = std::clamp(cell.y + j, 0, map.height() - 1);
      if (!map.is_free(x, y)) {
        return true;
      }
    }
  }
  return false;
}

// Signed distance from the waypoint to the point (positive on the left).
double compute_bound(const Waypoint & wp, const Point2d & p)
{
  const double angle = normalize_angle(std::atan2(p.y - wp.y, p.x - wp.x) - wp.psi);
  const double dx = p.x - wp.x;
  const double dy = p.y - wp.y;
  return sign(angle) * std::sqrt(dx * dx + dy * dy);
}

// Free segments on the line from the left border cell to the right border cell of the waypoint:
// the parts of the line without occupied cells that are wider than min_width.
std::vector<Segment> compute_free_segments(
  const OccupancyGridMap & map, const Waypoint & wp, const double min_width)
{
  std::vector<Segment> segments;
  const Cell left_border_cell = map.world_to_map(wp.left_border_cell.x, wp.left_border_cell.y);
  const Cell right_border_cell = map.world_to_map(wp.right_border_cell.x, wp.right_border_cell.y);
  const LinePixels line =
    draw_line_aa(left_border_cell.x, left_border_cell.y, right_border_cell.x, right_border_cell.y);

  Cell segment_start_cell = left_border_cell;
  Cell segment_end_cell = left_border_cell;
  bool found_free_cell = false;
  for (std::size_t k = 1; k < line.rr.size(); ++k) {
    const Cell cell{line.rr[k], line.cc[k]};
    const bool is_free = map.is_free(cell.x, cell.y);
    if (is_free) {
      found_free_cell = true;
      segment_end_cell = cell;
    }
    if ((!is_free || cell == right_border_cell) && found_free_cell) {
      segment_end_cell = cell;
      const Point2d segment_start = map.map_to_world(segment_start_cell.x, segment_start_cell.y);
      const Point2d segment_end = map.map_to_world(segment_end_cell.x, segment_end_cell.y);
      const double dx = segment_start.x - segment_end.x;
      const double dy = segment_start.y - segment_end.y;
      if (dx * dx + dy * dy > min_width * min_width) {
        segments.push_back(Segment{segment_start, segment_end});
      }
      segment_start_cell = cell;
      found_free_cell = false;
    } else if (!is_free && !found_free_cell) {
      segment_start_cell = cell;
      segment_end_cell = cell;
    }
  }
  return segments;
}

// Changes the combination to the next one and returns true, or returns false after the last one.
// combination[i] is the index of the segment chosen for step i, from 0 to counts[i] - 1. The
// indices count up like the digits of an odometer: the last one first, and when it passes its
// maximum it goes back to 0 and the one before it counts up.
bool next_combination(std::vector<int> & combination, const std::vector<int> & counts)
{
  for (int pos = static_cast<int>(combination.size()) - 1; pos >= 0; --pos) {
    const auto index = static_cast<std::size_t>(pos);
    ++combination[index];
    if (combination[index] < counts[index]) {
      return true;
    }
    combination[index] = 0;
  }
  return false;
}

class ObstaclePathBoundsBuilder
{
public:
  ObstaclePathBoundsBuilder(
    const ReferencePath & path, const OccupancyGridMap & map, const int wp_id, const Pose2d & pose,
    const int horizon, const double model_width, const double safety_margin)
  : path_(path),
    map_(map),
    wp_id_(wp_id),
    pose_(pose),
    horizon_(horizon),
    min_width_(model_width),
    safety_margin_(safety_margin)
  {
  }

  PathBoundsResult build()
  {
    for (int n = 0; n < horizon_; ++n) {
      free_segments_.push_back(
        compute_free_segments(map_, path_.get_waypoint(wp_id_ + n), min_width_));
    }
    select_segments();
    smooth_border_points();
    return PathBoundsResult{PathBounds{upper_bounds_, lower_bounds_}, log_messages_};
  }

private:
  // Selects one free segment for each step of the horizon.
  void select_segments()
  {
    int n = 0;
    while (n < horizon_) {
      const Waypoint & wp = path_.get_waypoint(wp_id_ + n);
      const std::vector<Segment> & segments = free_segments_[static_cast<std::size_t>(n)];
      if (segments.size() >= 2) {
        for (const int index : select_best_combination(n)) {
          const Segment & segment =
            free_segments_[static_cast<std::size_t>(n)][static_cast<std::size_t>(index)];
          add_constraint(path_.get_waypoint(wp_id_ + n), segment.left, segment.right);
          ++n;
        }
      } else if (segments.size() == 1) {
        add_constraint(wp, segments[0].left, segments[0].right);
        ++n;
      } else {
        log_messages_.push_back(
          {LogMessageKind::NoFreeSegment, "No feasible free segment found! wp_id: " +
                                            std::to_string(wp_id_) + ", n: " + std::to_string(n)});
        add_constraint(wp, Point2d{wp.x, wp.y}, Point2d{wp.x, wp.y});
        ++n;
      }
    }
  }

  // Tries all the combinations of the segments of up to 5 consecutive steps and returns the one
  // with the largest total width whose centers can be connected without collision.
  std::vector<int> select_best_combination(const int n) const
  {
    std::vector<int> counts{static_cast<int>(free_segments_[static_cast<std::size_t>(n)].size())};
    for (int i = n + 1; i < n + 5; ++i) {
      if (i >= horizon_ || free_segments_[static_cast<std::size_t>(i)].empty()) {
        break;
      }
      counts.push_back(static_cast<int>(free_segments_[static_cast<std::size_t>(i)].size()));
    }

    // Try every combination, starting from the first segment of every step.
    std::vector<int> combination(counts.size(), 0);
    std::vector<int> best;
    double best_length = 0.0;
    do {
      const double length = combination_length(n, combination);
      if (best.empty() || length > best_length) {
        best = combination;
        best_length = length;
      }
    } while (next_combination(combination, counts));
    return best;
  }

  // Total width of the segments of a combination for the steps n, n + 1, ... It is the collision
  // penalty when the line from the center of the previous segment (for n = 0, from the vehicle) to
  // the center of a segment crosses an occupied cell.
  double combination_length(const int n, const std::vector<int> & combination) const
  {
    Point2d previous_left;
    Point2d previous_right;
    if (n > 0) {
      previous_left = border_points_[static_cast<std::size_t>(n - 1)][0];
      previous_right = border_points_[static_cast<std::size_t>(n - 1)][1];
    } else {
      previous_left = Point2d{pose_.x, pose_.y};
      previous_right = Point2d{pose_.x, pose_.y};
    }
    double total = 0.0;
    for (std::size_t i = 0; i < combination.size(); ++i) {
      const Segment & segment =
        free_segments_[static_cast<std::size_t>(n) + i][static_cast<std::size_t>(combination[i])];
      const Point2d previous_center{
        (previous_left.x + previous_right.x) / 2., (previous_left.y + previous_right.y) / 2.};
      const Point2d segment_center{
        (segment.left.x + segment.right.x) / 2., (segment.left.y + segment.right.y) / 2.};
      if (has_collision_in_line(map_, previous_center, segment_center)) {
        return collision_penalty;
      }
      const double dx = segment.left.x - segment.right.x;
      const double dy = segment.left.y - segment.right.y;
      total += std::sqrt(dx * dx + dy * dy);
      previous_left = segment.left;
      previous_right = segment.right;
    }
    return total;
  }

  // Adds the bounds of one step from the left and the right end of its free segment.
  void add_constraint(const Waypoint & wp, const Point2d & left_point, const Point2d & right_point)
  {
    double ub = compute_bound(wp, left_point);
    double lb = compute_bound(wp, right_point);

    // When the segment is too narrow after the safety margin, give up the avoidance and use the
    // static bounds of the waypoint.
    if ((ub - lb) - 2.0 * safety_margin_ < min_segment_length) {
      ub = wp.ub;
      lb = wp.lb;
    }

    double ub_with_margin = ub - safety_margin_;
    double lb_with_margin = lb + safety_margin_;
    if (ub_with_margin < lb_with_margin) {
      log_messages_.push_back(
        {LogMessageKind::InfeasiblePath, "!!!! Infeasible path detected !!!!"});
      ub_with_margin = 0.0;
      lb_with_margin = 0.0;
    }

    const double angle_ub = normalize_angle(pi / 2 + wp.psi);
    const double angle_lb = normalize_angle(-pi / 2 + wp.psi);
    const Point2d left_point_with_margin{
      wp.x + ub_with_margin * std::cos(angle_ub), wp.y + ub_with_margin * std::sin(angle_ub)};
    const Point2d right_point_with_margin{
      wp.x - lb_with_margin * std::cos(angle_lb), wp.y - lb_with_margin * std::sin(angle_lb)};
    const Point2d left_border_point{wp.x + ub * std::cos(angle_ub), wp.y + ub * std::sin(angle_ub)};
    const Point2d right_border_point{
      wp.x - lb * std::cos(angle_lb), wp.y - lb * std::sin(angle_lb)};

    upper_bounds_.push_back(ub_with_margin);
    lower_bounds_.push_back(lb_with_margin);
    border_points_.push_back({left_border_point, right_border_point});
    border_points_with_margin_.push_back({left_point_with_margin, right_point_with_margin});
  }

  // Smooths the border points with the safety margin: when the angle between the lines to the
  // neighboring border points is larger than the threshold, the middle point is moved to the line
  // connecting the neighbors if it is on the safer side and not occupied.
  void smooth_border_points()
  {
    for (int mid = horizon_ - smoothing_search_horizon; mid >= smoothing_search_horizon; --mid) {
      smooth_border_point(mid);
    }
  }

  // Border point of a step moved onto a line between the points of its neighbors, and its bound.
  struct SmoothedBorder
  {
    Point2d point;
    double bound{0.0};
  };

  // Smooths the left (side 0) and the right (side 1) border point of the step.
  void smooth_border_point(const int mid)
  {
    const auto mid_index = static_cast<std::size_t>(mid);
    std::array<Point2d, 2> points = border_points_with_margin_[mid_index];
    std::array<double, 2> bounds{upper_bounds_[mid_index], lower_bounds_[mid_index]};
    for (std::size_t side = 0; side < 2; ++side) {
      if (const std::optional<SmoothedBorder> border = smoothed_border(mid, side)) {
        points[side] = border->point;
        bounds[side] = border->bound;
      }
    }
    // Moving the bounds independently may make ub < lb, which makes the QP infeasible. Smoothing
    // is optional, so the original values are kept in that case.
    if (bounds[0] < bounds[1]) {
      return;
    }
    border_points_with_margin_[mid_index] = points;
    upper_bounds_[mid_index] = bounds[0];
    lower_bounds_[mid_index] = bounds[1];
  }

  // Pairs of a step before and a step after `mid`, up to smoothing_search_horizon steps away,
  // the nearest ones first.
  std::vector<std::pair<int, int>> neighbor_pairs(const int mid) const
  {
    std::vector<int> before;
    std::vector<int> after;
    for (int i = 1; i <= smoothing_search_horizon; ++i) {
      if (mid - i >= 0) {
        before.push_back(mid - i);
      }
      if (mid + i < horizon_) {
        after.push_back(mid + i);
      }
    }
    std::vector<std::pair<int, int>> pairs;
    for (const int b : before) {
      for (const int a : after) {
        pairs.emplace_back(b, a);
      }
    }
    return pairs;
  }

  // The border point of the step on one side, moved onto the line between the points of the
  // first pair of neighbors that gives a valid point. std::nullopt when the point is not moved.
  std::optional<SmoothedBorder> smoothed_border(const int mid, const std::size_t side) const
  {
    const Point2d & point_mid = border_points_with_margin_[static_cast<std::size_t>(mid)][side];
    const std::vector<std::pair<int, int>> pairs = neighbor_pairs(mid);
    for (std::size_t i = 0; i < pairs.size(); ++i) {
      const Point2d & point_before =
        border_points_with_margin_[static_cast<std::size_t>(pairs[i].first)][side];
      const Point2d & point_after =
        border_points_with_margin_[static_cast<std::size_t>(pairs[i].second)][side];
      if (
        std::abs(calculate_angle(point_before, point_mid, point_after)) <
        smoothing_angle_threshold) {
        // The border is straight enough with this pair. With the nearest pair, the point is not
        // moved at all.
        const bool is_nearest_pair = (i == 0);
        if (is_nearest_pair) {
          return std::nullopt;
        }
        continue;
      }
      if (const auto border = border_on_line(mid, side, point_before, point_after)) {
        return border;
      }
    }
    return std::nullopt;
  }

  // The border point of the step moved onto the line between the two points, when it is on the
  // safer side of the current one and not occupied.
  std::optional<SmoothedBorder> border_on_line(
    const int mid, const std::size_t side, const Point2d & point_before,
    const Point2d & point_after) const
  {
    const auto mid_index = static_cast<std::size_t>(mid);
    const Waypoint & wp_mid = path_.get_waypoint(wp_id_ + mid);
    const Point2d & point_mid = border_points_with_margin_[mid_index][side];
    const std::optional<Point2d> new_point =
      calculate_intersection(Point2d{wp_mid.x, wp_mid.y}, point_mid, point_before, point_after);
    if (!new_point || !std::isfinite(new_point->x) || !std::isfinite(new_point->y)) {
      return std::nullopt;
    }
    const double new_bound = compute_bound(wp_mid, *new_point);
    if (!std::isfinite(new_bound)) {
      return std::nullopt;
    }
    // The safer side is a smaller upper bound (side 0) and a larger lower bound (side 1).
    const double bound_sign = (side == 0) ? 1.0 : -1.0;
    const double bound_mid = (side == 0) ? upper_bounds_[mid_index] : lower_bounds_[mid_index];
    if (bound_sign * new_bound > bound_sign * bound_mid) {
      return std::nullopt;
    }
    if (is_obstacle_around(map_, map_.world_to_map(new_point->x, new_point->y))) {
      return std::nullopt;
    }
    return SmoothedBorder{*new_point, new_bound};
  }

  const ReferencePath & path_;
  const OccupancyGridMap & map_;
  const int wp_id_;
  const Pose2d pose_;
  const int horizon_;
  const double min_width_;
  const double safety_margin_;

  // Free segments of each step of the horizon.
  std::vector<std::vector<Segment>> free_segments_;
  // Bounds of e_y of each step, with the safety margin.
  std::vector<double> upper_bounds_;
  std::vector<double> lower_bounds_;
  // Left ([0]) and right ([1]) border of the selected segment of each step, in world coordinates:
  // the points at the bounds without and with the safety margin.
  std::vector<std::array<Point2d, 2>> border_points_;
  std::vector<std::array<Point2d, 2>> border_points_with_margin_;
  std::vector<LogMessage> log_messages_;
};
}  // namespace

double safety_margin(const double width)
{
  return width / std::sqrt(2.0);
}

PathBounds simple_path_bounds(
  const ReferencePath & path, const int wp_id, const int horizon, const double safety_margin)
{
  PathBounds bounds;
  for (int n = 0; n < horizon; ++n) {
    const Waypoint & wp = path.get_waypoint(wp_id + n);
    double ub_with_margin = wp.ub - safety_margin;
    double lb_with_margin = wp.lb + safety_margin;
    if (ub_with_margin < lb_with_margin) {
      ub_with_margin = 0.0;
      lb_with_margin = 0.0;
    }
    bounds.ub.push_back(ub_with_margin);
    bounds.lb.push_back(lb_with_margin);
  }
  return bounds;
}

PathBoundsResult obstacle_path_bounds(
  const ReferencePath & path, const OccupancyGridMap & map, const int wp_id, const Pose2d & pose,
  const int horizon, const double model_width, const double safety_margin)
{
  return ObstaclePathBoundsBuilder(path, map, wp_id, pose, horizon, model_width, safety_margin)
    .build();
}

}  // namespace multi_purpose_mpc_ros
