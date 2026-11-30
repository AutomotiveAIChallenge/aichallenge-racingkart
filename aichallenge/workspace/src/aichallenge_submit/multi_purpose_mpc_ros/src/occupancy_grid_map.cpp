#include "occupancy_grid_map.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr std::int8_t free_cell = 1;
constexpr std::int8_t occupied_cell = 0;
// Holes (connected occupied regions) smaller than this are filled.
constexpr std::size_t hole_area_threshold = 5;

void fill_small_holes(std::vector<std::int8_t> & data, const int width, const int height)
{
  std::vector<bool> visited(data.size(), false);
  std::vector<std::size_t> component;
  std::vector<std::size_t> stack;
  for (std::size_t start = 0; start < data.size(); ++start) {
    if (visited[start] || data[start] != occupied_cell) {
      continue;
    }
    component.clear();
    stack.assign(1, start);
    visited[start] = true;
    while (!stack.empty()) {
      const std::size_t current = stack.back();
      stack.pop_back();
      component.push_back(current);
      const int cx = static_cast<int>(current % static_cast<std::size_t>(width));
      const int cy = static_cast<int>(current / static_cast<std::size_t>(width));
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = cx + dx;
          const int ny = cy + dy;
          if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
            continue;
          }
          const std::size_t next = static_cast<std::size_t>(ny) * static_cast<std::size_t>(width) +
                                   static_cast<std::size_t>(nx);
          if (!visited[next] && data[next] == occupied_cell) {
            visited[next] = true;
            stack.push_back(next);
          }
        }
      }
    }
    if (component.size() < hole_area_threshold) {
      for (const std::size_t cell : component) {
        data[cell] = free_cell;
      }
    }
  }
}
}  // namespace

std::vector<std::int8_t> process_map(
  const std::vector<std::uint8_t> & image, const int width, const int height,
  const double occupied_thresh)
{
  if (width <= 0 || height <= 0 || image.size() != static_cast<std::size_t>(width * height)) {
    throw std::invalid_argument("occupancy grid map image size does not match width x height");
  }
  std::vector<std::int8_t> data(image.size());
  // Pixel values are compared with the threshold without normalization, as in Python.
  std::transform(image.begin(), image.end(), data.begin(), [occupied_thresh](std::uint8_t v) {
    return static_cast<double>(v) >= occupied_thresh ? free_cell : occupied_cell;
  });
  fill_small_holes(data, width, height);
  return data;
}

OccupancyGridMap::OccupancyGridMap(
  const std::vector<std::uint8_t> & image, const int width, const int height,
  const OccupancyGridMapParams & params)
: width_(width),
  height_(height),
  params_(params),
  data_(process_map(image, width, height, params.occupied_thresh)),
  data_backup_(data_)
{
  if (params.resolution <= 0.0) {
    throw std::invalid_argument("occupancy grid map resolution must be positive");
  }
}

Cell OccupancyGridMap::world_to_map(const double x, const double y) const
{
  // int() in Python truncates toward zero; static_cast<int> does the same.
  int dx = static_cast<int>((x - params_.origin_x) / params_.resolution + 0.5);
  int dy = static_cast<int>(
    static_cast<double>(height_ - 1) - (y - params_.origin_y) / params_.resolution + 0.5);
  dx = std::clamp(dx, 0, width_ - 1);
  dy = std::clamp(dy, 0, height_ - 1);
  return Cell{dx, dy};
}

Point2d OccupancyGridMap::map_to_world(const double dx, const double dy) const
{
  const double x = static_cast<int>(dx + 0.5) * params_.resolution + params_.origin_x;
  const double y =
    (height_ - 1 - static_cast<int>(dy + 0.5)) * params_.resolution + params_.origin_y;
  return Point2d{x, y};
}

void OccupancyGridMap::add_obstacles(const std::vector<Obstacle> & obstacles)
{
  for (const auto & obstacle : obstacles) {
    const int radius_px = static_cast<int>(std::ceil(obstacle.radius / params_.resolution));
    const Cell center = world_to_map(obstacle.cx, obstacle.cy);
    // Same square as the numpy slice [c - r, c + r) with the mask x^2 + y^2 <= r^2.
    // NOTE: Python raises IndexError when the square crosses the map border; here the part
    // inside the map is drawn.
    for (int oy = -radius_px; oy < radius_px; ++oy) {
      for (int ox = -radius_px; ox < radius_px; ++ox) {
        if (ox * ox + oy * oy > radius_px * radius_px) {
          continue;
        }
        const int x = center.x + ox;
        const int y = center.y + oy;
        if (x < 0 || y < 0 || x >= width_ || y >= height_) {
          continue;
        }
        data_[index(x, y)] = occupied_cell;
      }
    }
  }
}

void OccupancyGridMap::reset()
{
  data_ = data_backup_;
}

}  // namespace multi_purpose_mpc_ros
