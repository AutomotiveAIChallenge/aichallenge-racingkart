#include "config_loader.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
YAML::Node get(const YAML::Node & node, const std::string & key)
{
  const YAML::Node value = node[key];
  if (!value) {
    throw std::runtime_error("missing key in config: " + key);
  }
  return value;
}

// Reads the list of numbers of a key, which must have `size` values (e.g. Q: [1.0, 2.0, 3.0]).
std::vector<double> get_numbers(
  const YAML::Node & node, const std::string & key, const std::size_t size)
{
  const YAML::Node value = get(node, key);
  if (!value.IsSequence() || value.size() != size) {
    throw std::runtime_error(
      "config key " + key + " must have " + std::to_string(size) + " values");
  }
  std::vector<double> numbers;
  for (std::size_t i = 0; i < size; ++i) {
    numbers.push_back(value[i].as<double>());
  }
  return numbers;
}

// Reads the next token of the PGM header, skipping comments.
std::string read_pgm_token(std::istream & stream)
{
  std::string token;
  while (stream >> token) {
    if (token[0] == '#') {
      std::string comment;
      std::getline(stream, comment);
      continue;
    }
    return token;
  }
  throw std::runtime_error("invalid PGM header");
}
}  // namespace

LoadedConfig load_config(const std::string & config_path, const bool use_obstacle_avoidance)
{
  const YAML::Node root = YAML::LoadFile(config_path);
  LoadedConfig loaded;
  loaded.save_config = get(get(root, "common"), "save_config").as<bool>();
  loaded.map_yaml_path = get(get(root, "map"), "yaml_path").as<std::string>();

  MpcControllerConfig & c = loaded.controller;
  const YAML::Node reference_path = get(root, "reference_path");
  c.reference_path.resolution = get(reference_path, "resolution").as<double>();
  c.reference_path.smoothing_distance = get(reference_path, "smoothing_distance").as<int>();
  c.reference_path.max_width = get(reference_path, "max_width").as<double>();
  c.reference_path.circular = get(reference_path, "circular").as<bool>();

  const YAML::Node model = get(root, "bicycle_model");
  c.wheel_base = get(model, "length").as<double>();
  c.vehicle_width = get(model, "width").as<double>();

  const YAML::Node mpc = get(root, "mpc");
  c.horizon = get(mpc, "N").as<int>();
  const std::vector<double> q = get_numbers(mpc, "Q", c.q.size());
  const std::vector<double> r = get_numbers(mpc, "R", c.r.size());
  const std::vector<double> qn = get_numbers(mpc, "QN", c.qn.size());
  std::copy(q.begin(), q.end(), c.q.begin());
  std::copy(r.begin(), r.end(), c.r.begin());
  std::copy(qn.begin(), qn.end(), c.qn.begin());
  c.v_max_kmh = get(mpc, "v_max").as<double>();
  c.a_min = get(mpc, "a_min").as<double>();
  c.a_max = get(mpc, "a_max").as<double>();
  c.ay_max = get(mpc, "ay_max").as<double>();
  c.delta_max_deg = get(mpc, "delta_max_deg").as<double>();
  c.steer_rate_max = get(mpc, "steer_rate_max").as<double>();
  c.control_rate = get(mpc, "control_rate").as<double>();
  c.steering_tire_angle_gain_var = get(mpc, "steering_tire_angle_gain_var").as<double>();
  c.accel_low_pass_gain = get(mpc, "accel_low_pass_gain").as<double>();
  c.steer_low_pass_gain = get(mpc, "steer_low_pass_gain").as<double>();
  c.wp_id_offset = get(mpc, "wp_id_offset").as<int>();
  c.use_max_kappa_pred = get(mpc, "use_max_kappa_pred").as<bool>();
  c.follow_center_of_drivable_area = get(mpc, "follow_center_of_drivable_area").as<bool>();

  const YAML::Node v2x = get(root, "v2x_obstacle_avoidance");
  c.vehicle_radius = get(v2x, "vehicle_radius").as<double>();
  c.v_max_safety = get(v2x, "v_max_safety").as<double>();
  c.position_jump_threshold = get(v2x, "position_jump_threshold").as<double>();

  c.use_obstacle_avoidance = use_obstacle_avoidance;
  return loaded;
}

OccupancyGridMap load_occupancy_grid_map(const std::string & map_yaml_path)
{
  const YAML::Node meta = YAML::LoadFile(map_yaml_path);
  OccupancyGridMapParams params;
  params.resolution = get(meta, "resolution").as<double>();
  params.origin_x = get(meta, "origin")[0].as<double>();
  params.origin_y = get(meta, "origin")[1].as<double>();
  params.occupied_thresh = get(meta, "occupied_thresh").as<double>();

  const std::filesystem::path image_path =
    std::filesystem::path(map_yaml_path).parent_path() / get(meta, "image").as<std::string>();
  std::ifstream stream(image_path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("cannot open the map image: " + image_path.string());
  }
  if (read_pgm_token(stream) != "P5") {
    throw std::runtime_error("only binary PGM (P5) is supported: " + image_path.string());
  }
  const int width = std::stoi(read_pgm_token(stream));
  const int height = std::stoi(read_pgm_token(stream));
  const int max_value = std::stoi(read_pgm_token(stream));
  if (max_value > 255) {
    throw std::runtime_error("only 8-bit PGM is supported: " + image_path.string());
  }
  stream.get();  // single whitespace after the header

  std::vector<std::uint8_t> image(
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
  stream.read(reinterpret_cast<char *>(image.data()), static_cast<std::streamsize>(image.size()));
  if (stream.gcount() != static_cast<std::streamsize>(image.size())) {
    throw std::runtime_error("the map image is shorter than its header: " + image_path.string());
  }
  return OccupancyGridMap(image, width, height, params);
}

}  // namespace multi_purpose_mpc_ros
