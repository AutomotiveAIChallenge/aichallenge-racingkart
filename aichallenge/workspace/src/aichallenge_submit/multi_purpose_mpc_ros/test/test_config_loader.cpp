#include "config_loader.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
namespace fs = std::filesystem;

// config.yaml in which every key has a value different from the others, so that a key read into
// the wrong field is detected.
const char * const config_with_distinct_values = R"(
common:
  save_config: true
map:
  yaml_path: "data/test_map.yaml"
reference_path:
  resolution: 0.61
  smoothing_distance: 3
  max_width: 6.1
  circular: false
bicycle_model:
  length: 1.11
  width: 2.31
mpc:
  N: 21
  Q: [1.01, 1.02, 1.03]
  R: [2.01, 2.02]
  QN: [3.01, 3.02, 3.03]
  v_max: 20.1
  a_min: -1.61
  a_max: 0.71
  ay_max: 6.51
  delta_max_deg: 32.1
  steer_rate_max: 0.351
  control_rate: 41.0
  steering_tire_angle_gain_var: 1.641
  accel_low_pass_gain: 0.91
  steer_low_pass_gain: 0.92
  wp_id_offset: 4
  use_max_kappa_pred: false
v2x_obstacle_avoidance:
  vehicle_radius: 0.51
  v_max_safety: 30.1
  position_jump_threshold: 5.1
)";

// Writes files into a temporary directory removed at the end of the test.
class TemporaryDirectory
{
public:
  TemporaryDirectory()
  : path_(
      fs::temp_directory_path() /
      ("mpc_config_loader_test_" +
       std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + "_" +
       ::testing::UnitTest::GetInstance()->current_test_info()->name()))
  {
    fs::create_directories(path_);
  }
  ~TemporaryDirectory() { fs::remove_all(path_); }

  std::string write(const std::string & name, const std::string & content) const
  {
    const fs::path file = path_ / name;
    std::ofstream(file, std::ios::binary) << content;
    return file.string();
  }

private:
  fs::path path_;
};

std::string remove_line(std::string text, const std::string & line)
{
  const auto pos = text.find(line);
  return pos == std::string::npos ? text : text.erase(pos, line.size());
}

constexpr char map_yaml[] =
  "image: map.pgm\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\noccupied_thresh: 0.65\n";

// 3 x 2 binary PGM: the first row is black, the second is white.
std::string make_pgm_3x2()
{
  return std::string("P5\n3 2\n255\n") + std::string(3, '\0') +
         std::string(3, static_cast<char>(255));
}

TEST(ConfigLoader, EachKeyIsReadIntoItsField)
{
  const TemporaryDirectory dir;
  const std::string path = dir.write("config.yaml", config_with_distinct_values);
  struct Expectation
  {
    const char * key;
    std::function<double(const MpcControllerConfig &)> field;
    double expected;
  };
  const std::vector<Expectation> expectations{
    {"reference_path.resolution", [](const auto & c) { return c.reference_path.resolution; }, 0.61},
    {"reference_path.smoothing_distance",
     [](const auto & c) { return c.reference_path.smoothing_distance; }, 3},
    {"reference_path.max_width", [](const auto & c) { return c.reference_path.max_width; }, 6.1},
    {"reference_path.circular", [](const auto & c) { return c.reference_path.circular; }, 0},
    {"bicycle_model.length", [](const auto & c) { return c.wheel_base; }, 1.11},
    {"bicycle_model.width", [](const auto & c) { return c.vehicle_width; }, 2.31},
    {"mpc.N", [](const auto & c) { return c.horizon; }, 21},
    {"mpc.Q[2]", [](const auto & c) { return c.q[2]; }, 1.03},
    {"mpc.R[1]", [](const auto & c) { return c.r[1]; }, 2.02},
    {"mpc.QN[0]", [](const auto & c) { return c.qn[0]; }, 3.01},
    {"mpc.v_max", [](const auto & c) { return c.v_max_kmh; }, 20.1},
    {"mpc.a_min", [](const auto & c) { return c.a_min; }, -1.61},
    {"mpc.a_max", [](const auto & c) { return c.a_max; }, 0.71},
    {"mpc.ay_max", [](const auto & c) { return c.ay_max; }, 6.51},
    {"mpc.delta_max_deg", [](const auto & c) { return c.delta_max_deg; }, 32.1},
    {"mpc.steer_rate_max", [](const auto & c) { return c.steer_rate_max; }, 0.351},
    {"mpc.control_rate", [](const auto & c) { return c.control_rate; }, 41.0},
    {"mpc.steering_tire_angle_gain_var",
     [](const auto & c) { return c.steering_tire_angle_gain_var; }, 1.641},
    {"mpc.accel_low_pass_gain", [](const auto & c) { return c.accel_low_pass_gain; }, 0.91},
    {"mpc.steer_low_pass_gain", [](const auto & c) { return c.steer_low_pass_gain; }, 0.92},
    {"mpc.wp_id_offset", [](const auto & c) { return c.wp_id_offset; }, 4},
    {"mpc.use_max_kappa_pred", [](const auto & c) { return c.use_max_kappa_pred; }, 0},
    {"v2x_obstacle_avoidance.vehicle_radius", [](const auto & c) { return c.vehicle_radius; },
     0.51},
    {"v2x_obstacle_avoidance.v_max_safety", [](const auto & c) { return c.v_max_safety; }, 30.1},
    {"v2x_obstacle_avoidance.position_jump_threshold",
     [](const auto & c) { return c.position_jump_threshold; }, 5.1},
  };
  const bool use_obstacle_avoidance = true;

  const LoadedConfig actual = load_config(path, use_obstacle_avoidance);

  for (const auto & e : expectations) {
    EXPECT_DOUBLE_EQ(e.field(actual.controller), e.expected) << e.key;
  }
  EXPECT_TRUE(actual.save_config);
  EXPECT_EQ(actual.map_yaml_path, "data/test_map.yaml");
  EXPECT_EQ(actual.controller.use_obstacle_avoidance, use_obstacle_avoidance);
}

TEST(ConfigLoader, MissingKeyThrows)
{
  const TemporaryDirectory dir;
  const std::string config_without_horizon = remove_line(config_with_distinct_values, "  N: 21\n");
  const std::string path = dir.write("config.yaml", config_without_horizon);

  EXPECT_THROW(load_config(path, false), std::runtime_error);
}

TEST(ConfigLoader, MapIsReadFromPgmNextToYaml)
{
  const TemporaryDirectory dir;
  dir.write("map.pgm", make_pgm_3x2());
  const std::string yaml_path = dir.write("map.yaml", map_yaml);
  const int expected_width = 3;
  const int expected_height = 2;

  const OccupancyGridMap actual = load_occupancy_grid_map(yaml_path);

  EXPECT_EQ(actual.width(), expected_width);
  EXPECT_EQ(actual.height(), expected_height);
  EXPECT_DOUBLE_EQ(actual.resolution(), 0.1);
}

TEST(ConfigLoader, AsciiPgmIsRejected)
{
  const TemporaryDirectory dir;
  const std::string ascii_pgm = "P2\n3 2\n255\n0 0 0\n255 255 255\n";
  dir.write("map.pgm", ascii_pgm);
  const std::string yaml_path = dir.write("map.yaml", map_yaml);

  EXPECT_THROW(load_occupancy_grid_map(yaml_path), std::runtime_error);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
