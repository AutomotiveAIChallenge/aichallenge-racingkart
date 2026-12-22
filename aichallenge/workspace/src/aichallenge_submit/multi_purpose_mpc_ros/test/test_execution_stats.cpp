#include "execution_stats.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using std::chrono::milliseconds;

constexpr std::size_t window_size = 50;
constexpr int report_every_three_records = 3;
const ExecutionStats::Clock::time_point start_time{};

TEST(ExecutionStats, ReportIsReturnedEveryThresholdRecords)
{
  ExecutionStats stats(window_size, report_every_three_records);

  const auto first = stats.record(start_time);
  const auto second = stats.record(start_time + milliseconds(25));
  const auto third = stats.record(start_time + milliseconds(50));
  const auto fourth = stats.record(start_time + milliseconds(75));

  EXPECT_FALSE(first.has_value());
  EXPECT_FALSE(second.has_value());
  EXPECT_TRUE(third.has_value());
  EXPECT_FALSE(fourth.has_value());
}

TEST(ExecutionStats, ReportHasOneLineForPeriodAndOneForEachLabel)
{
  ExecutionStats stats(window_size, report_every_three_records);
  stats.add_execution_time("control", 0.002);
  stats.add_execution_time("other", 0.001);
  const std::size_t expected_lines = 3;

  stats.record(start_time);
  stats.record(start_time + milliseconds(25));
  const auto actual = stats.record(start_time + milliseconds(50));

  ASSERT_TRUE(actual.has_value());
  EXPECT_EQ(actual->size(), expected_lines);
}

TEST(ExecutionStats, PeriodLineIsOmittedWithSingleRecord)
{
  // A period needs two records.
  const int report_every_record = 1;
  ExecutionStats stats(window_size, report_every_record);
  const std::size_t expected_lines = 0;

  const auto actual = stats.record(start_time);

  ASSERT_TRUE(actual.has_value());
  EXPECT_EQ(actual->size(), expected_lines);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros
