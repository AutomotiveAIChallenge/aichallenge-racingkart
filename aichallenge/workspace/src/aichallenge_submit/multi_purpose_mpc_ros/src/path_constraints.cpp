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

// A free segment between the left (ub) and right (lb) borders, in world coordinates.
struct Segment
{
  Point2d ub;
  Point2d lb;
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

// ReferencePath._compute_free_segments in Python: free segments on the line from the left
// border cell to the right border cell.
std::vector<Segment> compute_free_segments(
  const OccupancyGridMap & map, const Waypoint & wp, const double min_width)
{
  std::vector<Segment> segments;
  const Cell ub_p = map.world_to_map(wp.left_border_cell.x, wp.left_border_cell.y);
  const Cell lb_p = map.world_to_map(wp.right_border_cell.x, wp.right_border_cell.y);
  const LinePixels line = draw_line_aa(ub_p.x, ub_p.y, lb_p.x, lb_p.y);

  Cell ub_o = ub_p;
  Cell lb_o = ub_p;
  bool free_cells = false;
  for (std::size_t k = 1; k < line.rr.size(); ++k) {
    const Cell cell{line.rr[k], line.cc[k]};
    const bool is_free = map.is_free(cell.x, cell.y);
    if (is_free) {
      free_cells = true;
      lb_o = cell;
    }
    if ((!is_free || cell == lb_p) && free_cells) {
      lb_o = cell;
      const Point2d ub_w = map.map_to_world(ub_o.x, ub_o.y);
      const Point2d lb_w = map.map_to_world(lb_o.x, lb_o.y);
      const double dx = ub_w.x - lb_w.x;
      const double dy = ub_w.y - lb_w.y;
      if (dx * dx + dy * dy > min_width * min_width) {
        segments.push_back(Segment{ub_w, lb_w});
      }
      ub_o = cell;
      free_cells = false;
    } else if (!is_free && !free_cells) {
      ub_o = cell;
      lb_o = cell;
    }
  }
  return segments;
}

class PathConstraintsBuilder
{
public:
  PathConstraintsBuilder(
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

  PathConstraintsResult build()
  {
    for (int n = 0; n < horizon_; ++n) {
      free_segments_.push_back(
        compute_free_segments(map_, path_.get_waypoint(wp_id_ + n), min_width_));
    }
    select_segments();
    smooth_border_cells();
    return PathConstraintsResult{PathBounds{ub_hor_, lb_hor_}, log_messages_};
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
          const Segment & s =
            free_segments_[static_cast<std::size_t>(n)][static_cast<std::size_t>(index)];
          add_constraint(path_.get_waypoint(wp_id_ + n), s.ub, s.lb);
          ++n;
        }
      } else if (segments.size() == 1) {
        add_constraint(wp, segments[0].ub, segments[0].lb);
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

    std::vector<int> combination(counts.size(), 0);
    std::vector<int> best;
    double best_length = 0.0;
    while (true) {
      const double length = combination_length(n, combination);
      if (best.empty() || length > best_length) {
        best = combination;
        best_length = length;
      }
      // Next combination in the order of itertools.product (the last index changes fastest).
      int pos = static_cast<int>(combination.size()) - 1;
      while (pos >= 0 && ++combination[static_cast<std::size_t>(pos)] ==
                           counts[static_cast<std::size_t>(pos)]) {
        combination[static_cast<std::size_t>(pos)] = 0;
        --pos;
      }
      if (pos < 0) {
        break;
      }
    }
    return best;
  }

  double combination_length(const int n, const std::vector<int> & combination) const
  {
    Point2d ub_pw;
    Point2d lb_pw;
    if (n > 0) {
      ub_pw = border_cells_hor_[static_cast<std::size_t>(n - 1)][0];
      lb_pw = border_cells_hor_[static_cast<std::size_t>(n - 1)][1];
    } else {
      ub_pw = Point2d{pose_.x, pose_.y};
      lb_pw = Point2d{pose_.x, pose_.y};
    }
    double total = 0.0;
    for (std::size_t i = 0; i < combination.size(); ++i) {
      const Segment & s =
        free_segments_[static_cast<std::size_t>(n) + i][static_cast<std::size_t>(combination[i])];
      const Point2d mean_prev{(ub_pw.x + lb_pw.x) / 2., (ub_pw.y + lb_pw.y) / 2.};
      const Point2d mean_fs{(s.ub.x + s.lb.x) / 2., (s.ub.y + s.lb.y) / 2.};
      if (has_collision_in_line(map_, mean_prev, mean_fs)) {
        return collision_penalty;
      }
      const double dx = s.ub.x - s.lb.x;
      const double dy = s.ub.y - s.lb.y;
      total += std::sqrt(dx * dx + dy * dy);
      ub_pw = s.ub;
      lb_pw = s.lb;
    }
    return total;
  }

  void add_constraint(const Waypoint & wp, const Point2d & ub_ls, const Point2d & lb_ls)
  {
    double ub = compute_bound(wp, ub_ls);
    double lb = compute_bound(wp, lb_ls);

    // When the segment is too narrow after the safety margin, give up the avoidance and use the
    // static bounds of the waypoint.
    if ((ub - lb) - 2.0 * safety_margin_ < min_segment_length) {
      ub = wp.ub;
      lb = wp.lb;
    }

    double ub_sm = ub - safety_margin_;
    double lb_sm = lb + safety_margin_;
    if (ub_sm < lb_sm) {
      log_messages_.push_back(
        {LogMessageKind::InfeasiblePath, "!!!! Infeasible path detected !!!!"});
      ub_sm = 0.0;
      lb_sm = 0.0;
    }

    const double angle_ub = normalize_angle(pi / 2 + wp.psi);
    const double angle_lb = normalize_angle(-pi / 2 + wp.psi);
    const Point2d ub_sm_ls{wp.x + ub_sm * std::cos(angle_ub), wp.y + ub_sm * std::sin(angle_ub)};
    const Point2d lb_sm_ls{wp.x - lb_sm * std::cos(angle_lb), wp.y - lb_sm * std::sin(angle_lb)};
    const Point2d ub_cell{wp.x + ub * std::cos(angle_ub), wp.y + ub * std::sin(angle_ub)};
    const Point2d lb_cell{wp.x - lb * std::cos(angle_lb), wp.y - lb * std::sin(angle_lb)};

    ub_hor_.push_back(ub_sm);
    lb_hor_.push_back(lb_sm);
    border_cells_hor_.push_back({ub_cell, lb_cell});
    border_cells_hor_sm_.push_back({ub_sm_ls, lb_sm_ls});
  }

  // Smooths the border cells after the safety margin: when the angle between the lines to the
  // neighboring border cells is larger than the threshold, the middle cell is moved to the line
  // connecting the neighbors if it is on the safer side and not occupied.
  void smooth_border_cells()
  {
    for (int mid = horizon_ - smoothing_search_horizon; mid >= smoothing_search_horizon; --mid) {
      smooth_border_cell(mid);
    }
  }

  void smooth_border_cell(const int mid)
  {
    const auto mid_index = static_cast<std::size_t>(mid);
    const Waypoint & wp_mid = path_.get_waypoint(wp_id_ + mid);
    std::array<Point2d, 2> new_cells = border_cells_hor_sm_[mid_index];
    std::array<double, 2> new_bound_sm{ub_hor_[mid_index], lb_hor_[mid_index]};
    const std::array<Point2d, 2> orig_cells = border_cells_hor_sm_[mid_index];
    const std::array<double, 2> orig_bound_sm = new_bound_sm;

    std::vector<std::pair<int, int>> neighbor_pairs;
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
    for (const int b : before) {
      for (const int a : after) {
        neighbor_pairs.emplace_back(b, a);
      }
    }

    for (std::size_t index = 0; index < 2; ++index) {
      const double bound_sign = (index == 0) ? 1.0 : -1.0;
      const double bound_mid = orig_bound_sm[index];
      const Point2d cell_mid = border_cells_hor_sm_[mid_index][index];

      for (std::size_t i = 0; i < neighbor_pairs.size(); ++i) {
        const Point2d & cell_before =
          border_cells_hor_sm_[static_cast<std::size_t>(neighbor_pairs[i].first)][index];
        const Point2d & cell_after =
          border_cells_hor_sm_[static_cast<std::size_t>(neighbor_pairs[i].second)][index];
        const bool is_nearest_pair = (i == 0);

        if (
          std::abs(calculate_angle(cell_before, cell_mid, cell_after)) <
          smoothing_angle_threshold) {
          if (is_nearest_pair) {
            break;
          }
          continue;
        }
        const std::optional<Point2d> new_cell =
          calculate_intersection(Point2d{wp_mid.x, wp_mid.y}, cell_mid, cell_before, cell_after);
        if (!new_cell || !std::isfinite(new_cell->x) || !std::isfinite(new_cell->y)) {
          continue;
        }
        const double new_bound = compute_bound(wp_mid, *new_cell);
        if (!std::isfinite(new_bound)) {
          continue;
        }
        // Update only toward the safer side and only when the new cell is not occupied.
        if (bound_sign * new_bound > bound_sign * bound_mid) {
          continue;
        }
        if (is_obstacle_around(map_, map_.world_to_map(new_cell->x, new_cell->y))) {
          continue;
        }
        new_cells[index] = *new_cell;
        new_bound_sm[index] = new_bound;
        break;
      }
    }

    // Moving the bounds independently may make ub < lb, which makes the QP infeasible. Smoothing
    // is optional, so restore the original values in that case.
    if (new_bound_sm[0] < new_bound_sm[1]) {
      new_cells = orig_cells;
      new_bound_sm = orig_bound_sm;
    }
    border_cells_hor_sm_[mid_index] = new_cells;
    ub_hor_[mid_index] = new_bound_sm[0];
    lb_hor_[mid_index] = new_bound_sm[1];
  }

  const ReferencePath & path_;
  const OccupancyGridMap & map_;
  const int wp_id_;
  const Pose2d pose_;
  const int horizon_;
  const double min_width_;
  const double safety_margin_;

  std::vector<std::vector<Segment>> free_segments_;
  std::vector<double> ub_hor_;
  std::vector<double> lb_hor_;
  std::vector<std::array<Point2d, 2>> border_cells_hor_;
  std::vector<std::array<Point2d, 2>> border_cells_hor_sm_;
  std::vector<LogMessage> log_messages_;
};
}  // namespace

PathConstraintsResult update_path_constraints(
  const ReferencePath & path, const OccupancyGridMap & map, const int wp_id, const Pose2d & pose,
  const int horizon, const double model_width, const double safety_margin)
{
  return PathConstraintsBuilder(path, map, wp_id, pose, horizon, model_width, safety_margin)
    .build();
}

std::vector<PathBounds> create_simple_path_constraints(
  const ReferencePath & path, const int horizon, const double safety_margin)
{
  std::vector<PathBounds> table(static_cast<std::size_t>(path.size() - 1));
  for (int wp_id = 0; wp_id < path.size() - 1; ++wp_id) {
    PathBounds & row = table[static_cast<std::size_t>(wp_id)];
    for (int n = 0; n < horizon; ++n) {
      const Waypoint & wp = path.get_waypoint(wp_id + n);
      double ub_sm = wp.ub - safety_margin;
      double lb_sm = wp.lb + safety_margin;
      if (ub_sm < lb_sm) {
        ub_sm = 0.0;
        lb_sm = 0.0;
      }
      row.ub.push_back(ub_sm);
      row.lb.push_back(lb_sm);
    }
  }
  return table;
}

}  // namespace multi_purpose_mpc_ros
