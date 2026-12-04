#ifndef LOG_MESSAGE_HPP_
#define LOG_MESSAGE_HPP_

// Log messages that the core returns instead of logging; MpcControllerNode writes them.

#include <string>

namespace multi_purpose_mpc_ros
{

// Kind of a log message returned by the core. The node decides the log level of each kind and
// throttles the log output per kind, so that a message repeated every cycle does not hide the
// other messages. When a kind is added, add its case to MpcControllerNode::write_log() as well
// (the switch has no default, so -Wswitch warns about a missing case).
enum class LogMessageKind {
  PathRebuildFailed,
  SafetyMarginRelaxed,
  NoControlSignal,
  SolvedAfterInfeasible,
  NoFreeSegment,
  InfeasiblePath,
  V2xPositionJump,
  V2xVelocityTooHigh,
  QpSolverFailed,
  QpSolutionInaccurate,
  CommandNotFinite,
};

// Message printed by the Python implementation, returned to the caller instead of being logged.
struct LogMessage
{
  LogMessageKind kind{};
  std::string text;
};

}  // namespace multi_purpose_mpc_ros

#endif  // LOG_MESSAGE_HPP_
