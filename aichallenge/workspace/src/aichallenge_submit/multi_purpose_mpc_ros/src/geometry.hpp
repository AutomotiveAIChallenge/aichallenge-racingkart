#ifndef GEOMETRY_HPP_
#define GEOMETRY_HPP_

// Geometry helpers shared by the core: points and poses, angle wrapping and the cells on a line
// of the map.

#include <optional>
#include <vector>

namespace multi_purpose_mpc_ros
{

struct Point2d
{
  double x{0.0};
  double y{0.0};
};

struct Pose2d
{
  double x{0.0};
  double y{0.0};
  double psi{0.0};
};

// Pixel coordinates on the occupancy grid map (x: column, y: row).
struct Cell
{
  int x{0};
  int y{0};
};

inline bool operator==(const Cell & a, const Cell & b)
{
  return a.x == b.x && a.y == b.y;
}

// Cells on a line of the map: rr[k] and cc[k] are the two coordinates of the k-th cell, in the
// order from the start of the line to its end.
struct LinePixels
{
  std::vector<int> rr;
  std::vector<int> cc;
};

constexpr double pi = 3.14159265358979323846;

// Remainder of a / b in [0, b) for a positive divisor b, also for a negative dividend.
double positive_mod(double a, double b);
int positive_mod(int a, int b);

// Angle wrapped to [-pi, pi).
double normalize_angle(double angle);

// Cells on the line from (r0, c0) to (r1, c1), including the cells beside it that an
// anti-aliased line touches. Ported from skimage.draw.line_aa (scikit-image v0.24.0,
// BSD-3-Clause).
LinePixels draw_line_aa(int r0, int c0, int r1, int c1);

// Angle between the line p1-p2 and the line p2-p3 computed from their slopes.
double calculate_angle(const Point2d & p1, const Point2d & p2, const Point2d & p3);

// Intersection of the line through p1 and p2 and the line through p3 and p4.
std::optional<Point2d> calculate_intersection(
  const Point2d & p1, const Point2d & p2, const Point2d & p3, const Point2d & p4);

}  // namespace multi_purpose_mpc_ros

#endif  // GEOMETRY_HPP_
