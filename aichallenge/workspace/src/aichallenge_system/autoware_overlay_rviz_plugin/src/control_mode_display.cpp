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

#include "control_mode_display.hpp"

#include <QFont>
#include <QString>

namespace autoware_overlay_rviz_plugin
{
namespace
{
using autoware_auto_vehicle_msgs::msg::ControlModeReport;

// The selector reports its mode at 20 Hz: without a report for this long, it is shown as lost.
constexpr std::chrono::seconds report_timeout{1};

// Space on each side of the text inside the label [px].
constexpr double label_padding = 14.0;
constexpr double label_radius = 10.0;

struct Label
{
  const char * text;
  QColor color;
};

Label toLabel(const std::uint8_t mode)
{
  switch (mode) {
    case ControlModeReport::MANUAL:
      return {"MANUAL", QColor(230, 159, 0)};
    case ControlModeReport::AUTONOMOUS_STEER_ONLY:
      return {"AUTONOMOUS STEER ONLY", QColor(240, 228, 66)};
    case ControlModeReport::AUTONOMOUS:
      return {"AUTONOMOUS", QColor(86, 180, 106)};
    default:
      return {"UNKNOWN MODE", QColor(158, 158, 158)};
  }
}
}  // namespace

void ControlModeDisplay::updateControlModeData(
  const autoware_auto_vehicle_msgs::msg::ControlModeReport::ConstSharedPtr & msg)
{
  mode_ = msg->mode;
  receive_time_ = std::chrono::steady_clock::now();
}

void ControlModeDisplay::drawControlModeLabel(QPainter & painter, const QRectF & rect) const
{
  const bool has_report =
    receive_time_ && std::chrono::steady_clock::now() - *receive_time_ <= report_timeout;
  const Label label = has_report ? toLabel(mode_) : Label{"NO REPORT", QColor(158, 158, 158)};

  const QString text = QString("MODE: %1").arg(label.text);
  painter.setFont(QFont("Quicksand", 11, QFont::Bold));
  const double text_width = painter.fontMetrics().horizontalAdvance(text);

  // The label is as wide as its text.
  QRectF label_rect(0.0, 0.0, text_width + 2.0 * label_padding, rect.height());
  label_rect.moveCenter(rect.center());
  painter.setPen(Qt::NoPen);
  painter.setBrush(label.color);
  painter.drawRoundedRect(label_rect, label_radius, label_radius);

  painter.setPen(Qt::black);
  painter.drawText(label_rect, Qt::AlignCenter, text);
}

}  // namespace autoware_overlay_rviz_plugin
