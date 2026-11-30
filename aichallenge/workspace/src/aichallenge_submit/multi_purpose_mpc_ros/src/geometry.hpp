#ifndef GEOMETRY_HPP_
#define GEOMETRY_HPP_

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

// Pixels of an anti-aliased line, in the order produced by skimage.draw.line_aa.
struct LinePixels
{
  std::vector<int> rr;
  std::vector<int> cc;
};

constexpr double pi = 3.14159265358979323846;

// Same as numpy.mod for float64 (the result has the sign of the divisor).
double python_mod(double a, double b);

// np.mod(angle + pi, 2 * pi) - pi, which is the form used throughout the Python implementation.
double normalize_angle(double angle);

// Port of skimage.draw.line_aa (scikit-image v0.24.0, BSD-3-Clause).
LinePixels draw_line_aa(int r0, int c0, int r1, int c1);

// Angle between the line p1-p2 and the line p2-p3 computed from their slopes.
double calculate_angle(const Point2d & p1, const Point2d & p2, const Point2d & p3);

// Intersection of the line through p1 and p2 and the line through p3 and p4.
std::optional<Point2d> calculate_intersection(
  const Point2d & p1, const Point2d & p2, const Point2d & p3, const Point2d & p4);

// Sum of the values in the same order as numpy's pairwise summation (used by np.mean / np.sum).
double numpy_sum(const double * values, std::size_t n);

}  // namespace multi_purpose_mpc_ros

#endif  // GEOMETRY_HPP_
