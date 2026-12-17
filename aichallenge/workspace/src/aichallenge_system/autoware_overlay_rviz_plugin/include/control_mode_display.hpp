// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef CONTROL_MODE_DISPLAY_HPP_
#define CONTROL_MODE_DISPLAY_HPP_

#include <QColor>
#include <QPainter>
#include <QRectF>

#include "autoware_auto_vehicle_msgs/msg/control_mode_report.hpp"

#include <chrono>
#include <cstdint>
#include <optional>

namespace autoware_overlay_rviz_plugin
{

// Label of the driving mode reported by the control mode selector (control_mode_selector): MANUAL,
// AUTONOMOUS_STEER_ONLY or AUTONOMOUS, each with its own color. The selector reports its mode
// periodically, so the label turns to "NO REPORT" when the reports stop.
class ControlModeDisplay
{
public:
  void updateControlModeData(
    const autoware_auto_vehicle_msgs::msg::ControlModeReport::ConstSharedPtr & msg);

  // Draws the label centered in `rect`.
  void drawControlModeLabel(QPainter & painter, const QRectF & rect) const;

private:
  std::uint8_t mode_{0};
  std::optional<std::chrono::steady_clock::time_point> receive_time_;
};

}  // namespace autoware_overlay_rviz_plugin

#endif  // CONTROL_MODE_DISPLAY_HPP_
