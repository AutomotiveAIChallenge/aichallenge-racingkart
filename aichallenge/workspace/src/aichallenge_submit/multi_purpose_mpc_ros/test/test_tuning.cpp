// Unit tests of the functions of tuning.hpp that do not need a node. The declaration of the
// parameters is tested with the node (test_mpc_controller_node.cpp).

#include "tuning.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <string>

namespace multi_purpose_mpc_ros
{
namespace
{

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

}  // namespace
}  // namespace multi_purpose_mpc_ros
