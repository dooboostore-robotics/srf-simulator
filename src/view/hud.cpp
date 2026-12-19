#include "srf_simulator/view/hud.hpp"

#include <QFont>
#include <QPainter>
#include <QStringList>

#include <cmath>
#include <limits>

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

void draw_hud(QPainter& painter, const SimulatorSnapshot& snapshot, const HudState& state) {
  double nearest = std::numeric_limits<double>::infinity();
  for (float range : snapshot.scan_ranges) {
    if (std::isfinite(range)) nearest = std::min(nearest, static_cast<double>(range));
  }
  QStringList lines;
  lines << "SIM (TRUTH)";
  lines << QString("t=%1 s   pose: x=%2 y=%3 yaw=%4°")
               .arg(snapshot.time, 0, 'f', 1)
               .arg(snapshot.robot_pose.x, 0, 'f', 2)
               .arg(snapshot.robot_pose.y, 0, 'f', 2)
               .arg(snapshot.robot_pose.theta * 180.0 / kPi, 0, 'f', 0);
  lines << QString("cmd: v=%1 w=%2   wheels: %3° / %4°")
               .arg(snapshot.command.linear.x, 0, 'f', 2)
               .arg(snapshot.command.angular.z, 0, 'f', 2)
               .arg(snapshot.left_wheel * 180.0 / kPi, 0, 'f', 0)
               .arg(snapshot.right_wheel * 180.0 / kPi, 0, 'f', 0);
  lines << QString("objects: %1   nearest: %2 m   fps: %3")
               .arg(snapshot.objects.size())
               .arg(std::isfinite(nearest) ? QString::number(nearest, 'f', 2) : QString("-"))
               .arg(state.fps, 0, 'f', 1);
  lines << QString("follow: %1   lidar: %2   ceiling: %3   teleop x%4")
               .arg(state.follow ? "on" : "off")
               .arg(state.show_scan ? "on" : "off")
               .arg(state.ceiling)
               .arg(state.teleop_scale, 0, 'f', 2);

  QFont font("Menlo");
  font.setStyleHint(QFont::Monospace);
  font.setPixelSize(11);
  painter.setFont(font);
  const int line_height = 15;
  painter.fillRect(QRect(10, 10, 370, static_cast<int>(lines.size()) * line_height + 14), QColor(8, 10, 14, 180));
  painter.setPen(QColor(100, 235, 255));
  painter.drawText(18, 26, lines[0]);
  painter.setPen(QColor(225, 230, 240));
  for (int i = 1; i < lines.size(); ++i) painter.drawText(18, 26 + i * line_height, lines[i]);
}

void draw_waiting(QPainter& painter) {
  QFont font("Menlo");
  font.setPixelSize(12);
  painter.setFont(font);
  painter.setPen(QColor(130, 140, 155));
  painter.drawText(18, 30, "waiting for simulation...");
}

void FpsCounter::tick() {
  ++frames_;
  const qint64 elapsed = clock_.elapsed();
  if (elapsed >= 1000) {
    fps_ = frames_ * 1000.0 / static_cast<double>(elapsed);
    frames_ = 0;
    clock_.restart();
  }
}

HudOverlay::HudOverlay(std::function<void(QPainter&)> paint, QWidget* parent) : QWidget(parent), paint_(std::move(paint)) {
  setAttribute(Qt::WA_TransparentForMouseEvents);
}

void HudOverlay::paintEvent(QPaintEvent*) {
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);
  paint_(painter);
}

}  // namespace srf_simulator
