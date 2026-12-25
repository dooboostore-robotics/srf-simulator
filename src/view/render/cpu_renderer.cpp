#include "srf_simulator/view/render/cpu_renderer.hpp"

#include <QPainter>
#include <QPolygonF>
#include <QVector4D>

#include <algorithm>
#include <array>
#include <cmath>

#include "srf_engine/math.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;

// 카메라 뒤/근접 평면을 지나는 면을 통째로 버리지 않고 clip-space에서 자른다.
// QPainter는 깊이 버퍼가 없어서 면 하나가 사라지면 벽/퍽이 겹쳐 보인다.
std::vector<QVector4D> clip_w_positive(const std::vector<QVector4D>& input) {
  std::vector<QVector4D> output;
  output.reserve(input.size() + 1);
  for (std::size_t i = 0; i < input.size(); ++i) {
    const QVector4D& current = input[i];
    const QVector4D& previous = input[(i + input.size() - 1) % input.size()];
    const float current_distance = current.w() - 1e-6F;
    const float previous_distance = previous.w() - 1e-6F;
    const bool current_inside = current_distance >= 0.0F;
    const bool previous_inside = previous_distance >= 0.0F;
    if (current_inside != previous_inside) {
      const float t = previous_distance / (previous_distance - current_distance);
      output.push_back(previous + (current - previous) * t);
    }
    if (current_inside) output.push_back(current);
  }
  return output;
}

std::vector<QVector4D> clip_near_plane(const std::vector<QVector4D>& input) {
  std::vector<QVector4D> output;
  output.reserve(input.size() + 1);
  for (std::size_t i = 0; i < input.size(); ++i) {
    const QVector4D& current = input[i];
    const QVector4D& previous = input[(i + input.size() - 1) % input.size()];
    const float current_distance = current.z() + current.w();
    const float previous_distance = previous.z() + previous.w();
    const bool current_inside = current_distance >= 0.0F;
    const bool previous_inside = previous_distance >= 0.0F;
    if (current_inside != previous_inside) {
      const float t = previous_distance / (previous_distance - current_distance);
      output.push_back(previous + (current - previous) * t);
    }
    if (current_inside) output.push_back(current);
  }
  return output;
}

// 월드의 다각형을 화면 다각형으로 (카메라 뒤 · 근접 평면은 잘라 낸다). 그릴 게 없으면 빈 다각형
QPolygonF to_screen(const OrbitCamera& camera, const std::vector<QVector3D>& points) {
  std::vector<QVector4D> clip;
  clip.reserve(points.size());
  for (const auto& point : points) clip.push_back(camera.matrix() * QVector4D(point, 1.0F));
  clip = clip_w_positive(clip);
  if (clip.size() < 3) return {};
  clip = clip_near_plane(clip);
  if (clip.size() < 3) return {};
  QPolygonF polygon;
  for (const auto& point : clip) {
    if (point.w() <= 1e-6F) continue;
    const QVector3D ndc = point.toVector3D() / point.w();
    polygon << QPointF((ndc.x() + 1.0F) * 0.5F * static_cast<float>(camera.width()), (1.0F - ndc.y()) * 0.5F * static_cast<float>(camera.height()));
  }
  return polygon.size() < 3 ? QPolygonF{} : polygon;
}

void draw_line(QPainter& painter, const OrbitCamera& camera, const QVector3D& a, const QVector3D& b, const QColor& color, double width = 1.0) {
  const auto pa = camera.project(a);
  const auto pb = camera.project(b);
  if (!pa.visible || !pb.visible) return;
  painter.setPen(QPen(color, width));
  painter.drawLine(pa.point, pb.point);
}

void draw_floor(QPainter& painter, const OrbitCamera& camera) {
  constexpr float kHalf = 12.0F;
  const QPolygonF polygon = to_screen(camera, {QVector3D(-kHalf, -kHalf, 0.0F), QVector3D(kHalf, -kHalf, 0.0F), QVector3D(kHalf, kHalf, 0.0F),
                                               QVector3D(-kHalf, kHalf, 0.0F)});
  if (polygon.isEmpty()) return;
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(17, 21, 28));
  painter.drawPolygon(polygon);
}

void draw_grid(QPainter& painter, const OrbitCamera& camera) {
  constexpr double kStep = 0.5;
  constexpr int kHalf = 20;
  const float extent = static_cast<float>(kHalf * kStep);
  for (int i = -kHalf; i <= kHalf; ++i) {
    const float coordinate = static_cast<float>(i * kStep);
    const QColor color = i % 2 == 0 ? QColor(70, 78, 92, 65) : QColor(55, 62, 74, 40);
    draw_line(painter, camera, {coordinate, -extent, 0.0F}, {coordinate, extent, 0.0F}, color);
    draw_line(painter, camera, {-extent, coordinate, 0.0F}, {extent, coordinate, 0.0F}, color);
  }
  draw_line(painter, camera, {-10.0F, 0.0F, 0.0F}, {10.0F, 0.0F, 0.0F}, QColor(230, 90, 90, 140), 1.5);
  draw_line(painter, camera, {0.0F, -10.0F, 0.0F}, {0.0F, 10.0F, 0.0F}, QColor(90, 220, 120, 140), 1.5);
}

void draw_faces(QPainter& painter, const OrbitCamera& camera, const Scene& scene) {
  std::vector<const Face*> order;
  const std::vector<Face> mesh_faces = scene.mesh_faces();
  order.reserve(scene.faces().size() + mesh_faces.size());
  for (const auto& face : scene.faces()) {
    if (!face.decal) order.push_back(&face);  // 접촉 그림자는 그림을 곱하는 판이다: 그림이 없는 이 창에서는 흰 판이 된다
  }
  for (const auto& face : mesh_faces) order.push_back(&face);
  std::sort(order.begin(), order.end(), [](const Face* a, const Face* b) { return a->depth > b->depth; });
  // 면은 안티앨리어싱 없이 칠한다: 켜면 프레임당 ~75 ms (Retina, 사무실 장면) → 끄면 ~12 ms. 선 (격자 · 라이다 · 화살표) 은 켠다
  painter.setRenderHint(QPainter::Antialiasing, false);
  for (const Face* face : order) {
    const QPolygonF polygon = to_screen(camera, face->points);
    if (polygon.isEmpty()) continue;
    painter.setBrush(face->fill);
    painter.setPen(QPen(face->outline, 1.0));
    painter.drawPolygon(polygon);
  }
  painter.setBrush(Qt::NoBrush);
  painter.setRenderHint(QPainter::Antialiasing, true);
}

void draw_robot_arrow(QPainter& painter, const OrbitCamera& camera, const SimulatorSnapshot& snapshot) {
  const srf_engine::msgs::Transform base{{snapshot.robot_pose.x, snapshot.robot_pose.y, 0.0}, srf_engine::math::from_yaw(snapshot.robot_pose.theta)};
  const auto at = [&](double x, double y) {
    const auto p = srf_engine::math::apply(base, srf_engine::msgs::Vector3{x, y, 0.03});
    return QVector3D(static_cast<float>(p.x), static_cast<float>(p.y), 0.03F);
  };
  const QColor arrow(80, 235, 255, 240);
  draw_line(painter, camera, at(0.0, 0.0), at(0.45, 0.0), arrow, 2.5);
  draw_line(painter, camera, at(0.45, 0.0), at(0.32, 0.09), arrow, 2.0);
  draw_line(painter, camera, at(0.45, 0.0), at(0.32, -0.09), arrow, 2.0);
}

void draw_scan(QPainter& painter, const OrbitCamera& camera, const SimulatorSnapshot& snapshot) {
  if (snapshot.scan_ranges.empty()) return;
  QPolygonF points;
  const double increment = 2.0 * kPi / static_cast<double>(snapshot.scan_ranges.size());
  for (std::size_t i = 0; i < snapshot.scan_ranges.size(); ++i) {
    const float range = snapshot.scan_ranges[i];
    if (!std::isfinite(range)) continue;
    const double angle = snapshot.scan_pose.theta + static_cast<double>(i) * increment;
    const auto projected = camera.project(QVector3D(static_cast<float>(snapshot.scan_pose.x + range * std::cos(angle)),
                                                    static_cast<float>(snapshot.scan_pose.y + range * std::sin(angle)), 0.132F));
    if (projected.visible) points << projected.point;
  }
  painter.setPen(QPen(QColor(255, 80, 80, 240), 2.0));
  painter.drawPoints(points);
}

}  // namespace

void CpuRenderer::paint(QPainter& painter, const OrbitCamera& camera, const Scene& scene, const SimulatorSnapshot* snapshot, bool show_scan) const {
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.fillRect(QRect(0, 0, camera.width(), camera.height()), QColor(8, 11, 16));
  draw_floor(painter, camera);
  draw_grid(painter, camera);
  draw_faces(painter, camera, scene);
  if (snapshot == nullptr) return;
  if (show_scan) draw_scan(painter, camera, *snapshot);
  draw_robot_arrow(painter, camera, *snapshot);
}

}  // namespace srf_simulator
