#ifndef PEDAL_CONVERTER_HPP_
#define PEDAL_CONVERTER_HPP_

// Converts the pedal ratios of the manual controller to the acceleration of the control command.
//
// The conversion is a table for each pedal, given by the configuration and interpolated linearly.
// The tables are meant to hold the points of the accel and brake maps of raw_vehicle_cmd_converter:
// on the vehicle that node looks the acceleration up in its maps and gets the pedal ratios back, so
// the pedals follow the triggers as they do in the manual driving of the vehicle driver.
// The tables are not read from the map files: when the maps are changed, the configuration has to
// be updated by hand.

#include <vector>

namespace manual_controller
{

// Acceleration [m/s^2] at each pedal ratio. The ratios must be strictly increasing and there must
// be at least two points.
struct PedalTable
{
  std::vector<double> ratios;
  std::vector<double> accelerations;
};

struct PedalConverterConfig
{
  PedalTable accel;
  PedalTable brake;
  // The brake has priority over the accelerator when its ratio is above this value.
  double brake_priority_threshold;
};

class PedalConverter
{
public:
  // Throws std::invalid_argument when a table is not valid.
  explicit PedalConverter(const PedalConverterConfig & config);

  // Acceleration [m/s^2] for the pedal ratios. Ratios outside a table are limited to its ends.
  // The brake has priority: when it is pressed above the threshold the accelerator is ignored,
  // because one acceleration cannot express both pedals. Otherwise it is the acceleration of the
  // accelerator, which is the coasting one when the accelerator is released.
  double to_acceleration(double accel_ratio, double brake_ratio) const;

private:
  PedalConverterConfig config_;
};

}  // namespace manual_controller

#endif  // PEDAL_CONVERTER_HPP_
