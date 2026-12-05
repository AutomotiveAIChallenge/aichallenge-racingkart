#include "geometry.hpp"

#include <cmath>
#include <cstdlib>

namespace multi_purpose_mpc_ros
{

double positive_mod(const double a, const double b)
{
  const double mod = std::fmod(a, b);
  return (mod < 0.0) ? mod + b : mod;
}

int positive_mod(const int a, const int b)
{
  const int mod = a % b;
  return (mod < 0) ? mod + b : mod;
}

double normalize_angle(const double angle)
{
  return positive_mod(angle + pi, 2.0 * pi) - pi;
}

LinePixels draw_line_aa(const int r0, const int c0, const int r1, const int c1)
{
  LinePixels pixels;

  const int dc = std::abs(c0 - c1);
  const int dr = std::abs(r0 - r1);
  double err = dc - dr;

  const int sign_c = (c0 < c1) ? 1 : -1;
  const int sign_r = (r0 < r1) ? 1 : -1;
  const double ed = (dc + dr == 0) ? 1.0 : std::sqrt(static_cast<double>(dc * dc + dr * dr));

  int c = c0;
  int r = r0;
  while (true) {
    pixels.cc.push_back(c);
    pixels.rr.push_back(r);

    const double err_prime = err;
    const int c_prime = c;

    if (2 * err_prime >= -dc) {
      if (c == c1) {
        break;
      }
      if (err_prime + dr < ed) {
        pixels.cc.push_back(c);
        pixels.rr.push_back(r + sign_r);
      }
      err -= dr;
      c += sign_c;
    }

    if (2 * err_prime <= dr) {
      if (r == r1) {
        break;
      }
      if (dc - err_prime < ed) {
        pixels.cc.push_back(c_prime + sign_c);
        pixels.rr.push_back(r);
      }
      err += dc;
      r += sign_r;
    }
  }
  return pixels;
}

double calculate_angle(const Point2d & p1, const Point2d & p2, const Point2d & p3)
{
  const double dx12 = p2.x - p1.x;
  const double dx23 = p3.x - p2.x;
  // The slope is undefined for vertical lines. Return 0.0 ("almost straight") so that the
  // caller does not smooth with these points.
  if (dx12 == 0.0 || dx23 == 0.0) {
    return 0.0;
  }
  const double m1 = (p2.y - p1.y) / dx12;
  const double m2 = (p3.y - p2.y) / dx23;

  const double denom = 1.0 + m1 * m2;
  if (denom == 0.0) {
    return pi / 2.0;
  }
  return std::atan((m1 - m2) / denom);
}

std::optional<Point2d> calculate_intersection(
  const Point2d & p1, const Point2d & p2, const Point2d & p3, const Point2d & p4)
{
  const double dx12 = p2.x - p1.x;
  const double dx34 = p4.x - p3.x;
  // Lines including a vertical one are not handled; the caller does not smooth with them.
  if (dx12 == 0.0 || dx34 == 0.0) {
    return std::nullopt;
  }
  const double m1 = (p2.y - p1.y) / dx12;
  const double b1 = p1.y - m1 * p1.x;

  const double m2 = (p4.y - p3.y) / dx34;
  const double b2 = p3.y - m2 * p3.x;

  if (m1 == m2) {
    return std::nullopt;
  }

  const double x = (b2 - b1) / (m1 - m2);
  const double y = m1 * x + b1;
  return Point2d{x, y};
}

}  // namespace multi_purpose_mpc_ros
