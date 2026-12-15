#include "pedal_converter.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace manual_controller
{
namespace
{
void validate(const PedalTable & table, const std::string & name)
{
  if (table.ratios.size() != table.accelerations.size()) {
    throw std::invalid_argument(name + " table: ratios and accelerations differ in size");
  }
  if (table.ratios.size() < 2) {
    throw std::invalid_argument(name + " table: at least two points are required");
  }
  for (std::size_t i = 1; i < table.ratios.size(); ++i) {
    if (table.ratios[i] <= table.ratios[i - 1]) {
      throw std::invalid_argument(name + " table: ratios must be strictly increasing");
    }
  }
}

// Linear interpolation in the table. A ratio outside the table gets the value of its end.
double interpolate(const PedalTable & table, const double ratio)
{
  if (ratio <= table.ratios.front()) {
    return table.accelerations.front();
  }
  if (ratio >= table.ratios.back()) {
    return table.accelerations.back();
  }
  const auto upper = std::upper_bound(table.ratios.begin(), table.ratios.end(), ratio);
  const std::size_t i = static_cast<std::size_t>(upper - table.ratios.begin());
  const double t = (ratio - table.ratios[i - 1]) / (table.ratios[i] - table.ratios[i - 1]);
  return table.accelerations[i - 1] + t * (table.accelerations[i] - table.accelerations[i - 1]);
}
}  // namespace

PedalConverter::PedalConverter(const PedalConverterConfig & config) : config_(config)
{
  validate(config_.accel, "accel");
  validate(config_.brake, "brake");
}

double PedalConverter::to_acceleration(const double accel_ratio, const double brake_ratio) const
{
  if (brake_ratio > config_.brake_priority_threshold) {
    return interpolate(config_.brake, brake_ratio);
  }
  return interpolate(config_.accel, accel_ratio);
}

}  // namespace manual_controller
