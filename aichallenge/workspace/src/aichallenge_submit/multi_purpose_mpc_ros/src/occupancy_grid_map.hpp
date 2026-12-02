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
  double occupied_thresh{0.65};  // compared with the raw pixel values as in the Python version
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

  // World to map (w2m in Python). The result is clipped to the map.
  Cell world_to_map(double x, double y) const;
  // Map to world (m2w in Python). Returns the cell center.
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

// Binarizes the image and fills small holes. Same as Map.process_map() in Python
// (skimage.morphology.remove_small_holes with area_threshold=5 and 8-connectivity).
std::vector<std::int8_t> process_map(
  const std::vector<std::uint8_t> & image, int width, int height, double occupied_thresh);

}  // namespace multi_purpose_mpc_ros

#endif  // OCCUPANCY_GRID_MAP_HPP_
