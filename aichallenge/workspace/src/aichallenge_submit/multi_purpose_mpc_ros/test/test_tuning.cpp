// Unit tests of the functions of tuning.hpp that do not need a node. The declaration of the
// parameters is tested with the node (test_mpc_controller_node.cpp).

#include "test_utils.hpp"
#include "tuning.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <limits>
#include <optional>
#include <string>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::make_default_config;

TEST(ApplyTuningParameterTest, EachParameterIsWrittenToItsField)
{
  // Every parameter gets a value different from the others, so that a parameter written to the
  // wrong field is detected.
  MpcControllerConfig config;

  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("v_max", 10.5)));
  EXPECT_TRUE(
    apply_tuning_parameter(config, rclcpp::Parameter("steering_tire_angle_gain_var", 1.1)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("Q0", 0.01)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("Q1", 0.02)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("Q2", 0.03)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("R0", 0.04)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("R1", 0.05)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("QN0", 0.06)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("QN1", 0.07)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("QN2", 0.08)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("ay_max", 3.3)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("accel_low_pass_gain", 0.4)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("steer_low_pass_gain", 0.6)));
  EXPECT_TRUE(apply_tuning_parameter(config, rclcpp::Parameter("wp_id_offset", 7)));

  EXPECT_DOUBLE_EQ(config.v_max_kmh, 10.5);
  EXPECT_DOUBLE_EQ(config.steering_tire_angle_gain_var, 1.1);
  EXPECT_DOUBLE_EQ(config.q[0], 0.01);
  EXPECT_DOUBLE_EQ(config.q[1], 0.02);
  EXPECT_DOUBLE_EQ(config.q[2], 0.03);
  EXPECT_DOUBLE_EQ(config.r[0], 0.04);
  EXPECT_DOUBLE_EQ(config.r[1], 0.05);
  EXPECT_DOUBLE_EQ(config.qn[0], 0.06);
  EXPECT_DOUBLE_EQ(config.qn[1], 0.07);
  EXPECT_DOUBLE_EQ(config.qn[2], 0.08);
  EXPECT_DOUBLE_EQ(config.ay_max, 3.3);
  EXPECT_DOUBLE_EQ(config.accel_low_pass_gain, 0.4);
  EXPECT_DOUBLE_EQ(config.steer_low_pass_gain, 0.6);
  EXPECT_EQ(config.wp_id_offset, 7);
}

TEST(ApplyTuningParameterTest, OtherParameterIsNotApplied)
{
  // use_stats is a parameter of the node, but not a tuning parameter.
  MpcControllerConfig config;

  EXPECT_FALSE(apply_tuning_parameter(config, rclcpp::Parameter("use_stats", true)));
}

TEST(FindInvalidTuningTest, DefaultConfigIsValid)
{
  EXPECT_FALSE(find_invalid_tuning(make_default_config()).has_value());
}

TEST(FindInvalidTuningTest, ValuesAtTheEndsOfTheRangesAreValid)
{
  // 0 for v_max, the weights, ay_max and the offset; 0 and 1 for the low pass gains.
  MpcControllerConfig config = make_default_config();
  config.v_max_kmh = 0.0;
  config.q = {0.0, 0.0, 0.0};
  config.r = {0.0, 0.0};
  config.qn = {0.0, 0.0, 0.0};
  config.ay_max = 0.0;
  config.accel_low_pass_gain = 0.0;
  config.steer_low_pass_gain = 1.0;
  config.wp_id_offset = 0;

  EXPECT_FALSE(find_invalid_tuning(config).has_value());
}

TEST(FindInvalidTuningTest, NegativeVMaxIsInvalid)
{
  // v_max is the upper bound of std::clamp(v_ref, 0, v_max).
  MpcControllerConfig config = make_default_config();
  config.v_max_kmh = -1.0;

  const std::optional<std::string> actual = find_invalid_tuning(config);

  ASSERT_TRUE(actual.has_value());
  EXPECT_NE(actual->find("v_max"), std::string::npos);
}

TEST(FindInvalidTuningTest, ZeroSteeringGainIsInvalid)
{
  // The steering rate limit is divided by the gain.
  MpcControllerConfig config = make_default_config();
  config.steering_tire_angle_gain_var = 0.0;

  const std::optional<std::string> actual = find_invalid_tuning(config);

  ASSERT_TRUE(actual.has_value());
  EXPECT_NE(actual->find("steering_tire_angle_gain_var"), std::string::npos);
}

TEST(FindInvalidTuningTest, NegativeWeightIsInvalid)
{
  // Each weight is checked: the reason names the negative one.
  const double negative = -1.0;
  MpcControllerConfig q0 = make_default_config();
  MpcControllerConfig q1 = make_default_config();
  MpcControllerConfig q2 = make_default_config();
  MpcControllerConfig r0 = make_default_config();
  MpcControllerConfig r1 = make_default_config();
  MpcControllerConfig qn0 = make_default_config();
  MpcControllerConfig qn1 = make_default_config();
  MpcControllerConfig qn2 = make_default_config();
  q0.q[0] = negative;
  q1.q[1] = negative;
  q2.q[2] = negative;
  r0.r[0] = negative;
  r1.r[1] = negative;
  qn0.qn[0] = negative;
  qn1.qn[1] = negative;
  qn2.qn[2] = negative;

  EXPECT_EQ(find_invalid_tuning(q0).value_or("").rfind("Q0 ", 0), 0u);
  EXPECT_EQ(find_invalid_tuning(q1).value_or("").rfind("Q1 ", 0), 0u);
  EXPECT_EQ(find_invalid_tuning(q2).value_or("").rfind("Q2 ", 0), 0u);
  EXPECT_EQ(find_invalid_tuning(r0).value_or("").rfind("R0 ", 0), 0u);
  EXPECT_EQ(find_invalid_tuning(r1).value_or("").rfind("R1 ", 0), 0u);
  EXPECT_EQ(find_invalid_tuning(qn0).value_or("").rfind("QN0 ", 0), 0u);
  EXPECT_EQ(find_invalid_tuning(qn1).value_or("").rfind("QN1 ", 0), 0u);
  EXPECT_EQ(find_invalid_tuning(qn2).value_or("").rfind("QN2 ", 0), 0u);
}

TEST(FindInvalidTuningTest, NegativeAyMaxIsInvalid)
{
  // The speed limit in curves is sqrt(ay_max / curvature).
  MpcControllerConfig config = make_default_config();
  config.ay_max = -1.0;

  const std::optional<std::string> actual = find_invalid_tuning(config);

  ASSERT_TRUE(actual.has_value());
  EXPECT_NE(actual->find("ay_max"), std::string::npos);
}

TEST(FindInvalidTuningTest, LowPassGainOutsideZeroToOneIsInvalid)
{
  MpcControllerConfig above_one = make_default_config();
  MpcControllerConfig negative = make_default_config();
  above_one.steer_low_pass_gain = 1.5;
  negative.accel_low_pass_gain = -0.1;

  EXPECT_EQ(find_invalid_tuning(above_one).value_or("").rfind("steer_low_pass_gain ", 0), 0u);
  EXPECT_EQ(find_invalid_tuning(negative).value_or("").rfind("accel_low_pass_gain ", 0), 0u);
}

TEST(FindInvalidTuningTest, NegativeWaypointOffsetIsInvalid)
{
  MpcControllerConfig config = make_default_config();
  config.wp_id_offset = -1;

  const std::optional<std::string> actual = find_invalid_tuning(config);

  ASSERT_TRUE(actual.has_value());
  EXPECT_NE(actual->find("wp_id_offset"), std::string::npos);
}

TEST(FindInvalidTuningTest, InfiniteValueIsInvalid)
{
  // An infinite weight is not negative, but it makes the commands NaN.
  MpcControllerConfig config = make_default_config();
  config.q[0] = std::numeric_limits<double>::infinity();

  const std::optional<std::string> actual = find_invalid_tuning(config);

  ASSERT_TRUE(actual.has_value());
  EXPECT_NE(actual->find("Q0"), std::string::npos);
  EXPECT_NE(actual->find("finite"), std::string::npos);
}

TEST(FindInvalidTuningTest, NanIsInvalid)
{
  MpcControllerConfig nan_v_max = make_default_config();
  MpcControllerConfig nan_gain = make_default_config();
  nan_v_max.v_max_kmh = std::numeric_limits<double>::quiet_NaN();
  nan_gain.steer_low_pass_gain = std::numeric_limits<double>::quiet_NaN();

  EXPECT_TRUE(find_invalid_tuning(nan_v_max).has_value());
  EXPECT_TRUE(find_invalid_tuning(nan_gain).has_value());
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
