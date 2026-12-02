#ifndef EXECUTION_STATS_HPP_
#define EXECUTION_STATS_HPP_

// Statistics of the control period and the processing time (node layer, no ROS). The node
// records them and logs the report when use_stats is set.

#include <chrono>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace multi_purpose_mpc_ros
{

// Control period and processing time statistics over a sliding window
// (ExecutionStats in execution_stats.py).
class ExecutionStats
{
public:
  using Clock = std::chrono::steady_clock;

  ExecutionStats(std::size_t window_size, int record_count_threshold);

  // Records one control cycle. Returns the report lines every record_count_threshold cycles.
  std::optional<std::vector<std::string>> record(Clock::time_point now);
  // Records the processing time of the labeled process.
  void add_execution_time(const std::string & label, double seconds);

private:
  std::vector<std::string> report() const;

  std::size_t window_size_;
  int record_count_threshold_;
  int record_count_{0};
  std::optional<Clock::time_point> last_time_;
  std::deque<double> periods_;
  std::map<std::string, std::deque<double>> execution_times_;
};

}  // namespace multi_purpose_mpc_ros

#endif  // EXECUTION_STATS_HPP_
