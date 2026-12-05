// Ported from test/test_v2x_vehicle_tracker.py. The velocity is observed through the predictions at
// t = 0 and t = 1 s (position and position + velocity).

#include "v2x_vehicle_tracker.hpp"

#include <gtest/gtest.h>

#include <string>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
struct Vehicle
{
  std::string id;
  double x;
  double y;
};
using Predictions = std::vector<std::pair<std::string, std::vector<Point2d>>>;

constexpr double v_max_safety = 30.0;          // [m/s]
constexpr double small_jump_threshold = 5.0;   // [m]
constexpr double large_jump_threshold = 20.0;  // [m], no jump in the normal movements below
constexpr double huge_jump_threshold = 200.0;  // [m], to observe only the velocity limit

// d2 moves from (0, 0) to (5, 2.5) in 0.5 s: (10, 5) m/s.
constexpr char vehicle_id[] = "d2";
const Vehicle d2_at_start{vehicle_id, 0.0, 0.0};
const Vehicle d2_after_half_second{vehicle_id, 5.0, 2.5};
const Point2d d2_velocity{10.0, 5.0};
// d3 moves from (10, 10) to (10, 12.5) in 0.5 s: (0, 5) m/s.
const Vehicle d3_at_start{"d3", 10.0, 10.0};
const Vehicle d3_after_half_second{"d3", 10.0, 12.5};

v2x_msgs::msg::V2XVehiclePositionArray make_msg(
  const double stamp_sec, const std::vector<Vehicle> & vehicles)
{
  v2x_msgs::msg::V2XVehiclePositionArray msg;
  for (const Vehicle & vehicle : vehicles) {
    v2x_msgs::msg::V2XVehiclePosition v;
    v.header.stamp.sec = static_cast<int32_t>(stamp_sec);
    v.header.stamp.nanosec =
      static_cast<uint32_t>((stamp_sec - static_cast<int32_t>(stamp_sec)) * 1e9);
    v.vehicle_id = vehicle.id;
    v.position.x = vehicle.x;
    v.position.y = vehicle.y;
    msg.vehicles.push_back(v);
  }
  return msg;
}

// Velocity of the vehicle: prediction at t = 1 s minus prediction at t = 0 s.
Point2d velocity_of(const V2xVehicleTracker & tracker, const std::string & id)
{
  for (const auto & prediction : tracker.predict_all({0.0, 1.0})) {
    const std::string & predicted_id = prediction.first;
    const std::vector<Point2d> & points = prediction.second;
    if (predicted_id == id) {
      return Point2d{points[1].x - points[0].x, points[1].y - points[0].y};
    }
  }
  ADD_FAILURE() << "vehicle " << id << " is not predicted";
  return Point2d{};
}

TEST(V2xVehicleTracker, TwoSamplesGiveFiniteDifferenceVelocity)
{
  V2xVehicleTracker tracker(v_max_safety, large_jump_threshold);
  tracker.update(make_msg(0.0, {d2_at_start}));
  tracker.update(make_msg(0.5, {d2_after_half_second}));
  const Point2d expected = d2_velocity;

  const Point2d actual = velocity_of(tracker, vehicle_id);

  EXPECT_NEAR(actual.x, expected.x, 1e-9);
  EXPECT_NEAR(actual.y, expected.y, 1e-9);
}

TEST(V2xVehicleTracker, SingleSampleGivesZeroVelocity)
{
  V2xVehicleTracker tracker(v_max_safety, small_jump_threshold);
  tracker.update(make_msg(0.0, {d2_at_start}));
  const Point2d expected{0.0, 0.0};

  const Point2d actual = velocity_of(tracker, vehicle_id);

  EXPECT_DOUBLE_EQ(actual.x, expected.x);
  EXPECT_DOUBLE_EQ(actual.y, expected.y);
}

TEST(V2xVehicleTracker, PredictionsFollowConstantVelocityFromLatestSample)
{
  // From (5, 2.5) at (10, 5) m/s: t = 0, 0.5, 1.0 -> (5, 2.5), (10, 5), (15, 7.5).
  V2xVehicleTracker tracker(v_max_safety, large_jump_threshold);
  tracker.update(make_msg(0.0, {d2_at_start}));
  tracker.update(make_msg(0.5, {d2_after_half_second}));
  const std::vector<double> prediction_times{0.0, 0.5, 1.0};
  const std::vector<Point2d> expected{{5.0, 2.5}, {10.0, 5.0}, {15.0, 7.5}};

  const Predictions actual = tracker.predict_all(prediction_times);

  ASSERT_EQ(actual.size(), 1U);
  ASSERT_EQ(actual[0].second.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(actual[0].second[i].x, expected[i].x, 1e-9);
    EXPECT_NEAR(actual[0].second[i].y, expected[i].y, 1e-9);
  }
}

TEST(V2xVehicleTracker, PositionJumpResetsVelocityAndReturnsLogMessage)
{
  // 100 m in 0.1 s is a jump (> 5 m): the velocity is reset.
  V2xVehicleTracker tracker(v_max_safety, small_jump_threshold);
  tracker.update(make_msg(0.0, {d2_at_start}));
  const Vehicle d2_after_jump{vehicle_id, 100.0, 0.0};
  const std::size_t expected_log_messages = 1;
  const Point2d expected_velocity{0.0, 0.0};

  const auto log_messages = tracker.update(make_msg(0.1, {d2_after_jump}));

  ASSERT_EQ(log_messages.size(), expected_log_messages);
  EXPECT_EQ(log_messages[0].kind, LogMessageKind::V2xPositionJump);
  const Point2d velocity = velocity_of(tracker, vehicle_id);
  EXPECT_DOUBLE_EQ(velocity.x, expected_velocity.x);
  EXPECT_DOUBLE_EQ(velocity.y, expected_velocity.y);
}

TEST(V2xVehicleTracker, VelocityAboveSafetyLimitIsZeroedAndReturnsLogMessage)
{
  // 50 m in 0.05 s = 1000 m/s > 30 m/s.
  V2xVehicleTracker tracker(v_max_safety, huge_jump_threshold);
  tracker.update(make_msg(0.0, {d2_at_start}));
  const Vehicle d2_too_fast{vehicle_id, 50.0, 0.0};
  const std::size_t expected_log_messages = 1;
  const Point2d expected_velocity{0.0, 0.0};

  const auto log_messages = tracker.update(make_msg(0.05, {d2_too_fast}));

  ASSERT_EQ(log_messages.size(), expected_log_messages);
  EXPECT_EQ(log_messages[0].kind, LogMessageKind::V2xVelocityTooHigh);
  const Point2d velocity = velocity_of(tracker, vehicle_id);
  EXPECT_DOUBLE_EQ(velocity.x, expected_velocity.x);
  EXPECT_DOUBLE_EQ(velocity.y, expected_velocity.y);
}

TEST(V2xVehicleTracker, SameStampGivesZeroVelocity)
{
  V2xVehicleTracker tracker(v_max_safety, large_jump_threshold);
  const double same_stamp = 1.0;
  tracker.update(make_msg(same_stamp, {d2_at_start}));
  tracker.update(make_msg(same_stamp, {d2_after_half_second}));
  const Point2d expected{0.0, 0.0};

  const Point2d actual = velocity_of(tracker, vehicle_id);

  EXPECT_DOUBLE_EQ(actual.x, expected.x);
  EXPECT_DOUBLE_EQ(actual.y, expected.y);
}

TEST(V2xVehicleTracker, VehiclesAreTrackedIndependently)
{
  V2xVehicleTracker tracker(v_max_safety, large_jump_threshold);
  tracker.update(make_msg(0.0, {d2_at_start, d3_at_start}));
  tracker.update(make_msg(0.5, {d2_after_half_second, d3_after_half_second}));
  const Point2d expected_d3{0.0, 5.0};

  const Point2d actual_d2 = velocity_of(tracker, vehicle_id);
  const Point2d actual_d3 = velocity_of(tracker, "d3");

  EXPECT_NEAR(actual_d2.x, d2_velocity.x, 1e-9);
  EXPECT_NEAR(actual_d2.y, d2_velocity.y, 1e-9);
  EXPECT_NEAR(actual_d3.x, expected_d3.x, 1e-9);
  EXPECT_NEAR(actual_d3.y, expected_d3.y, 1e-9);
}

TEST(V2xVehicleTracker, OnlyVehiclesInLatestMessageArePredicted)
{
  // d3 is not in the second message.
  V2xVehicleTracker tracker(v_max_safety, large_jump_threshold);
  tracker.update(make_msg(0.0, {d2_at_start, d3_at_start}));
  tracker.update(make_msg(0.5, {d2_after_half_second}));
  const std::string expected_id = vehicle_id;

  const Predictions actual = tracker.predict_all({0.0});

  ASSERT_EQ(actual.size(), 1U);
  EXPECT_EQ(actual[0].first, expected_id);
}

TEST(V2xVehicleTracker, PredictionsAreFlattenedToObstaclesWithRadius)
{
  // Two predicted points of d2 and one of d3 -> 3 obstacles in that order.
  const Predictions predictions{{"d2", {{1.0, 2.0}, {3.0, 4.0}}}, {"d3", {{5.0, 6.0}}}};
  const double vehicle_radius = 0.5;
  const std::size_t expected_count = 3;
  const Point2d expected_second_center{3.0, 4.0};

  const std::vector<Obstacle> actual = predictions_to_obstacles(predictions, vehicle_radius);

  ASSERT_EQ(actual.size(), expected_count);
  EXPECT_DOUBLE_EQ(actual[1].cx, expected_second_center.x);
  EXPECT_DOUBLE_EQ(actual[1].cy, expected_second_center.y);
  EXPECT_DOUBLE_EQ(actual[2].radius, vehicle_radius);
}

TEST(V2xVehicleTracker, EmptyPredictionsGiveNoObstacles)
{
  const Predictions no_predictions;
  const double vehicle_radius = 0.5;

  const std::vector<Obstacle> actual = predictions_to_obstacles(no_predictions, vehicle_radius);

  EXPECT_TRUE(actual.empty());
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
