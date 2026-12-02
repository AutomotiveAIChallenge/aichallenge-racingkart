// Equivalence tests against the golden data generated from the Python implementation
// (test/golden/generate_golden.py). The same inputs are given to the C++ implementation and the
// outputs are compared.

#include "config_loader.hpp"
#include "geometry.hpp"
#include "mpc_controller.hpp"
#include "occupancy_grid_map.hpp"
#include "osqp_solver.hpp"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
constexpr char package_dir[] = MPC_PACKAGE_DIR;

// Directory of the golden data: test/data/golden (committed scenarios), or the directory given by
// the environment variable MPC_GOLDEN_DIR (e.g. all the scenarios generated with --all).
std::string golden_dir()
{
  const char * const env = std::getenv("MPC_GOLDEN_DIR");
  if (env != nullptr && *env != '\0') {
    return std::string(env) + "/";
  }
  return std::string(MPC_PACKAGE_DIR) + "/test/data/golden/";
}

// Every JSON file in the golden directory except map.json is a scenario.
std::vector<std::string> find_scenarios()
{
  std::vector<std::string> scenarios;
  for (const auto & entry : std::filesystem::directory_iterator(golden_dir())) {
    const std::filesystem::path & path = entry.path();
    if (path.extension() == ".json" && path.stem() != "map") {
      scenarios.push_back(path.stem().string());
    }
  }
  std::sort(scenarios.begin(), scenarios.end());
  return scenarios;
}

// Tolerances. The QP data are computed with the same formulas, the solution is computed by OSQP
// whose termination tolerance is 1e-3.
constexpr double path_tolerance = 1e-9;
constexpr double qp_tolerance = 1e-6;
constexpr double command_tolerance = 1e-3;

std::vector<double> to_vector(const YAML::Node & node)
{
  std::vector<double> v;
  for (const auto & e : node) {
    v.push_back(e.as<double>());
  }
  return v;
}

void expect_near_vector(
  const std::vector<double> & actual, const std::vector<double> & expected, const double tolerance,
  const std::string & label)
{
  ASSERT_EQ(actual.size(), expected.size()) << label;
  for (std::size_t i = 0; i < expected.size(); ++i) {
    // OSQP_INFTY (1e30) and infinity are the same bound.
    if (std::abs(expected[i]) >= 1e30 && std::abs(actual[i]) >= 1e30) {
      continue;
    }
    EXPECT_NEAR(actual[i], expected[i], tolerance * std::max(1.0, std::abs(expected[i])))
      << label << "[" << i << "]";
  }
}

std::vector<double> to_dense(const CscMatrix & m)
{
  std::vector<double> dense(static_cast<std::size_t>(m.rows * m.cols), 0.0);
  for (int c = 0; c < m.cols; ++c) {
    for (int k = m.col_pointers[static_cast<std::size_t>(c)];
         k < m.col_pointers[static_cast<std::size_t>(c) + 1]; ++k) {
      dense[static_cast<std::size_t>(m.row_indices[static_cast<std::size_t>(k)] * m.cols + c)] =
        m.values[static_cast<std::size_t>(k)];
    }
  }
  return dense;
}

std::vector<double> to_dense(const YAML::Node & triplets)
{
  const int rows = triplets["rows"].as<int>();
  const int cols = triplets["cols"].as<int>();
  std::vector<double> dense(static_cast<std::size_t>(rows * cols), 0.0);
  for (std::size_t k = 0; k < triplets["v"].size(); ++k) {
    dense[static_cast<std::size_t>(
      triplets["i"][k].as<int>() * cols + triplets["j"][k].as<int>())] =
      triplets["v"][k].as<double>();
  }
  return dense;
}

autoware_auto_planning_msgs::msg::Trajectory create_trajectory(const YAML::Node & golden)
{
  autoware_auto_planning_msgs::msg::Trajectory trajectory;
  trajectory.header.frame_id = "map";
  const YAML::Node t = golden["trajectory"];
  for (std::size_t i = 0; i < t["x"].size(); ++i) {
    autoware_auto_planning_msgs::msg::TrajectoryPoint p;
    p.pose.position.x = t["x"][i].as<double>();
    p.pose.position.y = t["y"][i].as<double>();
    p.longitudinal_velocity_mps = t["v"][i].as<float>();
    trajectory.points.push_back(p);
  }
  return trajectory;
}

nav_msgs::msg::Odometry create_odometry(const YAML::Node & odom)
{
  nav_msgs::msg::Odometry msg;
  msg.header.frame_id = "map";
  const double yaw = odom["yaw"].as<double>();
  msg.pose.pose.position.x = odom["x"].as<double>();
  msg.pose.pose.position.y = odom["y"].as<double>();
  msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
  msg.pose.pose.orientation.w = std::cos(yaw / 2.0);
  msg.twist.twist.linear.x = odom["v"].as<double>();
  return msg;
}

v2x_msgs::msg::V2XVehiclePositionArray create_v2x(
  const YAML::Node & vehicles, const int64_t stamp_ns)
{
  v2x_msgs::msg::V2XVehiclePositionArray msg;
  msg.header.frame_id = "map";
  for (const auto & v : vehicles) {
    v2x_msgs::msg::V2XVehiclePosition p;
    p.header.frame_id = "map";
    p.header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000);
    p.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000);
    p.vehicle_id = v["id"].as<std::string>();
    p.position.x = v["x"].as<double>();
    p.position.y = v["y"].as<double>();
    msg.vehicles.push_back(p);
  }
  return msg;
}

TEST(GoldenEquivalence, MapAndLineDrawingMatchPython)
{
  const YAML::Node golden = YAML::LoadFile(golden_dir() + "map.json");
  for (const auto & entry : golden["maps"]) {
    const YAML::Node m = entry.second;
    const OccupancyGridMap map =
      load_occupancy_grid_map(std::string(package_dir) + "/" + m["yaml_path"].as<std::string>());
    ASSERT_EQ(map.height(), m["height"].as<int>());
    ASSERT_EQ(map.width(), m["width"].as<int>());
    int free_count = 0;
    for (int y = 0; y < map.height(); ++y) {
      for (int x = 0; x < map.width(); ++x) {
        free_count += map.is_free(x, y) ? 1 : 0;
      }
    }
    EXPECT_EQ(free_count, m["free_cell_count"].as<int>()) << entry.first.as<std::string>();
    for (const auto & cell : m["filled_cells"]) {
      EXPECT_TRUE(map.is_free(cell[1].as<int>(), cell[0].as<int>()));
    }
  }
  for (const auto & line : golden["line_aa"]) {
    const LinePixels pixels = draw_line_aa(
      line["r0"].as<int>(), line["c0"].as<int>(), line["r1"].as<int>(), line["c1"].as<int>());
    std::vector<int> rr;
    std::vector<int> cc;
    for (const auto & v : line["rr"]) {
      rr.push_back(v.as<int>());
    }
    for (const auto & v : line["cc"]) {
      cc.push_back(v.as<int>());
    }
    EXPECT_EQ(pixels.rr, rr);
    EXPECT_EQ(pixels.cc, cc);
  }
}

// Replaces the numbers so that only the wording is compared (Python and C++ format floats
// differently, e.g. "5.0" and "5").
std::string normalize_message(const std::string & message)
{
  static const std::regex number(R"(-?[0-9]+(\.[0-9]+)?(e[-+]?[0-9]+)?)");
  return std::regex_replace(message, number, "#");
}

std::vector<std::string> normalize_messages(std::vector<std::string> messages)
{
  for (auto & m : messages) {
    m = normalize_message(m);
  }
  std::sort(messages.begin(), messages.end());
  return messages;
}

std::vector<std::string> texts_of(const std::vector<LogMessage> & messages)
{
  std::vector<std::string> texts;
  for (const auto & m : messages) {
    texts.push_back(m.text);
  }
  return texts;
}

std::vector<std::string> to_strings(const YAML::Node & node)
{
  std::vector<std::string> v;
  for (const auto & e : node) {
    v.push_back(e.as<std::string>());
  }
  return v;
}

// Same mapping as the parameter callback of the Python node.
TuningUpdate create_tuning_update(const YAML::Node & parameters)
{
  TuningUpdate update;
  for (const auto & p : parameters) {
    const std::string name = p["name"].as<std::string>();
    const YAML::Node value = p["value"];
    if (name == "v_max") {
      update.v_max_kmh = value.as<double>();
    } else if (name == "steering_tire_angle_gain_var") {
      update.steering_tire_angle_gain_var = value.as<double>();
    } else if (name.rfind("QN", 0) == 0) {
      update.qn.at(static_cast<std::size_t>(std::stoi(name.substr(2)))) = value.as<double>();
    } else if (name[0] == 'Q') {
      update.q.at(static_cast<std::size_t>(std::stoi(name.substr(1)))) = value.as<double>();
    } else if (name[0] == 'R') {
      update.r.at(static_cast<std::size_t>(std::stoi(name.substr(1)))) = value.as<double>();
    } else if (name == "ay_max") {
      update.ay_max = value.as<double>();
    } else if (name == "accel_low_pass_gain") {
      update.accel_low_pass_gain = value.as<double>();
    } else if (name == "steer_low_pass_gain") {
      update.steer_low_pass_gain = value.as<double>();
    } else if (name == "wp_id_offset") {
      update.wp_id_offset = value.as<int>();
    } else {
      throw std::runtime_error("unknown parameter in golden data: " + name);
    }
  }
  return update;
}

void apply_config_overrides(const YAML::Node & overrides, MpcControllerConfig & config)
{
  for (const auto & o : overrides) {
    const std::string key = o.first.as<std::string>();
    if (key == "reference_path.circular") {
      config.reference_path.circular = o.second.as<bool>();
    } else {
      throw std::runtime_error("unknown config override in golden data: " + key);
    }
  }
}

class GoldenScenario : public ::testing::TestWithParam<std::string>
{
};

TEST_P(GoldenScenario, OutputsMatchPython)
{
  const YAML::Node golden = YAML::LoadFile(golden_dir() + GetParam() + ".json");
  LoadedConfig config = load_config(
    std::string(package_dir) + "/config/" + golden["config_file"].as<std::string>(),
    golden["use_obstacle_avoidance"].as<bool>());
  apply_config_overrides(golden["config_overrides"], config.controller);
  const OccupancyGridMap map =
    load_occupancy_grid_map(std::string(package_dir) + "/" + config.map_yaml_path);
  const auto trajectory = create_trajectory(golden);
  const YAML::Node cycles = golden["cycles"];

  // Reference path built at the start.
  const auto path = create_reference_path(map, trajectory, config.controller.reference_path);
  ASSERT_TRUE(path.has_value());
  const YAML::Node ref = golden["reference_path_initial"];
  ASSERT_EQ(path->size(), static_cast<int>(ref["x"].size()));
  std::vector<double> x, y, psi, kappa, v_ref, ub, lb, border;
  for (const auto & wp : path->waypoints()) {
    x.push_back(wp.x);
    y.push_back(wp.y);
    psi.push_back(wp.psi);
    kappa.push_back(wp.kappa);
    v_ref.push_back(wp.v_ref);
    ub.push_back(wp.ub);
    lb.push_back(wp.lb);
    border.insert(
      border.end(), {wp.left_border_cell.x, wp.left_border_cell.y, wp.right_border_cell.x,
                     wp.right_border_cell.y});
  }
  std::vector<double> expected_border;
  for (const auto & b : ref["static_border_cells"]) {
    const std::vector<double> v = to_vector(b);
    expected_border.insert(expected_border.end(), v.begin(), v.end());
  }
  expect_near_vector(x, to_vector(ref["x"]), path_tolerance, "x");
  expect_near_vector(y, to_vector(ref["y"]), path_tolerance, "y");
  expect_near_vector(psi, to_vector(ref["psi"]), path_tolerance, "psi");
  expect_near_vector(kappa, to_vector(ref["kappa"]), path_tolerance, "kappa");
  expect_near_vector(v_ref, to_vector(ref["v_ref"]), path_tolerance, "v_ref");
  expect_near_vector(ub, to_vector(ref["ub"]), path_tolerance, "ub");
  expect_near_vector(lb, to_vector(ref["lb"]), path_tolerance, "lb");
  expect_near_vector(border, expected_border, path_tolerance, "border");

  // Control cycles.
  int64_t stamp_ns = golden["start_time_ns"].as<int64_t>();
  auto controller = MpcController::create(
    config.controller, map, trajectory, create_odometry(cycles[0]["odom"]), rclcpp::Time(stamp_ns));
  ASSERT_TRUE(controller.has_value());
  bool control_enabled = true;
  for (std::size_t k = 0; k < cycles.size(); ++k) {
    const YAML::Node c = cycles[k];
    const std::string label = GetParam() + " cycle " + std::to_string(k);
    stamp_ns = c["stamp_ns"].as<int64_t>();
    if (c["stop_request"].as<bool>()) {
      control_enabled = false;
    }
    if (!c["parameters"].IsNull()) {
      controller->update_tuning(create_tuning_update(c["parameters"]));
    }
    if (!c["v2x"].IsNull()) {
      const std::vector<std::string> warnings =
        texts_of(controller->update_v2x(create_v2x(c["v2x"], stamp_ns)));
      EXPECT_EQ(normalize_messages(warnings), normalize_messages(to_strings(c["v2x_warnings"])))
        << label;
    }
    // The Python implementation raised an exception in this cycle.
    if (!c["command"]) {
      ASSERT_FALSE(golden["exception"].IsNull()) << label;
      EXPECT_EQ(golden["exception"]["cycle"].as<std::size_t>(), k);
      EXPECT_THROW(
        controller->run(
          create_odometry(c["odom"]), trajectory, rclcpp::Time(stamp_ns), control_enabled),
        std::exception)
        << label;
      break;
    }
    const ControlResult r = controller->run(
      create_odometry(c["odom"]), trajectory, rclcpp::Time(stamp_ns), control_enabled);

    EXPECT_EQ(
      normalize_messages(texts_of(r.log_messages)), normalize_messages(to_strings(c["printed"])))
      << label;

    EXPECT_EQ(r.solver.setup_count, c["qp_setup_count"].as<int>()) << label;
    if (c["qp"] && !c["qp"].IsNull()) {
      const YAML::Node qp = c["qp"][c["qp"].size() - 1];
      if (qp["q"]) {
        expect_near_vector(r.solver.problem.q, to_vector(qp["q"]), qp_tolerance, label + " q");
        expect_near_vector(r.solver.problem.l, to_vector(qp["l"]), qp_tolerance, label + " l");
        expect_near_vector(r.solver.problem.u, to_vector(qp["u"]), qp_tolerance, label + " u");
      }
      if (qp["P"]) {
        expect_near_vector(
          to_dense(r.solver.problem.p), to_dense(qp["P"]), qp_tolerance, label + " P");
        expect_near_vector(
          to_dense(r.solver.problem.a), to_dense(qp["A"]), qp_tolerance, label + " A");
      }
      if (qp["x"]) {
        expect_near_vector(
          r.solver.solution.x, to_vector(qp["x"]), command_tolerance, label + " x");
      }
    }
    const YAML::Node cmd = c["command"];
    EXPECT_NEAR(r.command_raw.longitudinal.speed, cmd["speed"].as<double>(), command_tolerance)
      << label;
    EXPECT_NEAR(
      r.command_raw.longitudinal.acceleration, cmd["acceleration"].as<double>(), command_tolerance)
      << label;
    EXPECT_NEAR(
      r.command_raw.lateral.steering_tire_angle, cmd["steering_raw"].as<double>(),
      command_tolerance)
      << label;
    EXPECT_NEAR(
      r.command.lateral.steering_tire_angle, cmd["steering"].as<double>(), command_tolerance)
      << label;
    EXPECT_EQ(r.prediction_marker.has_value(), !c["prediction"].IsNull()) << label;
  }
}

INSTANTIATE_TEST_SUITE_P(
  Python, GoldenScenario, ::testing::ValuesIn(find_scenarios()),
  [](const ::testing::TestParamInfo<std::string> & info) { return info.param; });

}  // namespace
}  // namespace multi_purpose_mpc_ros
