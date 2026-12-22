#ifndef CONFIG_LOADER_HPP_
#define CONFIG_LOADER_HPP_

// File IO of the node layer: reads config.yaml into MpcControllerConfig and the occupancy grid
// map (yaml and PGM). Uses yaml-cpp but no ROS.

#include "mpc_controller_config.hpp"
#include "occupancy_grid_map.hpp"

#include <string>

namespace multi_purpose_mpc_ros
{

struct LoadedConfig
{
  MpcControllerConfig controller;
  bool save_config{false};
  std::string map_yaml_path;  // relative to the package share directory
};

// Reads config.yaml / config_<track>.yaml. use_obstacle_avoidance is a ROS parameter and is given
// separately. Throws std::runtime_error when a key is missing.
LoadedConfig load_config(const std::string & config_path, bool use_obstacle_avoidance);

// Reads the map yaml (image, resolution, origin, occupied_thresh) and the PGM (P5) image.
OccupancyGridMap load_occupancy_grid_map(const std::string & map_yaml_path);

}  // namespace multi_purpose_mpc_ros

#endif  // CONFIG_LOADER_HPP_
