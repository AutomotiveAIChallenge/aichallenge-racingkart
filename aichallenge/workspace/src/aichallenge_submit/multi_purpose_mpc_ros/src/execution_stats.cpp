#include "execution_stats.hpp"

#include <algorithm>
#include <cstdio>
#include <deque>
#include <numeric>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
struct Summary
{
  double average{0.0};
  double min{0.0};
  double max{0.0};
};

Summary summarize(const std::deque<double> & values)
{
  return Summary{
    std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size()),
    *std::min_element(values.begin(), values.end()),
    *std::max_element(values.begin(), values.end())};
}
}  // namespace

ExecutionStats::ExecutionStats(const std::size_t window_size, const int record_count_threshold)
: window_size_(window_size), record_count_threshold_(record_count_threshold)
{
}

std::optional<std::vector<std::string>> ExecutionStats::record(const Clock::time_point now)
{
  if (last_time_) {
    periods_.push_back(std::chrono::duration<double>(now - *last_time_).count());
    if (periods_.size() > window_size_) {
      periods_.pop_front();
    }
  }
  last_time_ = now;
  if (++record_count_ < record_count_threshold_) {
    return std::nullopt;
  }
  record_count_ = 0;
  return report();
}

void ExecutionStats::add_execution_time(const std::string & label, const double seconds)
{
  std::deque<double> & times = execution_times_[label];
  times.push_back(seconds);
  if (times.size() > window_size_) {
    times.pop_front();
  }
}

std::vector<std::string> ExecutionStats::report() const
{
  std::vector<std::string> lines;
  char buffer[256];
  if (!periods_.empty()) {
    const Summary p = summarize(periods_);
    // The minimum rate comes from the maximum period and the maximum rate from the minimum one.
    std::snprintf(
      buffer, sizeof(buffer),
      "Ave: %.2f Hz (%.2f ms), Min: %.2f Hz (%.2f ms), Max: %.2f Hz (%.2f ms)", 1.0 / p.average,
      p.average * 1000.0, 1.0 / p.max, p.max * 1000.0, 1.0 / p.min, p.min * 1000.0);
    lines.emplace_back(buffer);
  }
  for (const auto & entry : execution_times_) {
    const std::string & label = entry.first;
    const std::deque<double> & times = entry.second;
    if (times.empty()) {
      continue;
    }
    const Summary t = summarize(times);
    std::snprintf(
      buffer, sizeof(buffer), "  [%s] Ave: %.2f ms, Min: %.2f ms, Max: %.2f ms", label.c_str(),
      t.average * 1000.0, t.min * 1000.0, t.max * 1000.0);
    lines.emplace_back(buffer);
  }
  return lines;
}

}  // namespace multi_purpose_mpc_ros
