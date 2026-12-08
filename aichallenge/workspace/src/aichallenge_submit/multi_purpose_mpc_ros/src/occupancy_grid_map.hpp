#ifndef OCCUPANCY_GRID_MAP_HPP_
#define OCCUPANCY_GRID_MAP_HPP_

// Occupancy grid map (core): binarization of the PGM image, coordinate conversion and the
// circular obstacles drawn on it.

#include "geometry.hpp"

#include <cstdint>
#include <vector>

namespace multi_purpose_mpc_ros
{

struct OccupancyGridMapParams
{
  double resolution{0.1};        // [m/px]
  double origin_x{0.0};          // x of the bottom-left corner [m]
  double origin_y{0.0};          // y of the bottom-left corner [m]
  double occupied_thresh{0.65};  // a pixel is free when its raw value (0-255) is this or more
};

struct Obstacle
{
  double cx{0.0};
  double cy{0.0};
  double radius{0.0};
};

// Occupancy grid map with free (1) and occupied (0) cells.
class OccupancyGridMap
{
public:
  // `image` holds the raw PGM pixels in row-major order (the first row is the top of the map).
  OccupancyGridMap(
    const std::vector<std::uint8_t> & image, int width, int height,
    const OccupancyGridMapParams & params);

  // Cell of the map at the world position (x, y) [m]. The result is clipped to the map.
  Cell world_to_map(double x, double y) const;
  // World position [m] of the center of the cell (dx: column, dy: row).
  Point2d map_to_world(double dx, double dy) const;

  bool is_free(int x, int y) const { return data_[index(x, y)] == 1; }

  void add_obstacles(const std::vector<Obstacle> & obstacles);
  // Removes all obstacles (restores the processed map).
  void reset();

  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return params_.resolution; }

private:
  std::size_t index(int x, int y) const
  {
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(x);
  }

  int width_;
  int height_;
  OccupancyGridMapParams params_;
  std::vector<std::int8_t> data_;
  std::vector<std::int8_t> data_backup_;
};

// Binarizes the image (1: free, 0: occupied) and fills small holes: a group of fewer than 5
// occupied cells that touch each other (also diagonally) becomes free.
std::vector<std::int8_t> process_map(
  const std::vector<std::uint8_t> & image, int width, int height, double occupied_thresh);

}  // namespace multi_purpose_mpc_ros

#endif  // OCCUPANCY_GRID_MAP_HPP_
