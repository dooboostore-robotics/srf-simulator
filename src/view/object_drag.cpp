#include "srf_simulator/view/object_drag.hpp"

#include <algorithm>
#include <cmath>

namespace srf_simulator {

namespace {
// 커서에 가장 가까운 (화면 거리) 집을 수 있는 물체
const SnapshotObject* pick(const OrbitCamera& camera, const SimulatorSnapshot* snapshot, const QPointF& cursor) {
  if (snapshot == nullptr) return nullptr;
  constexpr double kPickRadiusPx = 26.0;
  const SnapshotObject* best = nullptr;
  double best_distance = kPickRadiusPx;
  for (const auto& object : snapshot->objects) {
    if (object.held || object.is_static) continue;
    const QVector3D center(static_cast<float>(object.pose.x), static_cast<float>(object.pose.y), static_cast<float>(object.z + object.height * 0.5));
    const auto projected = camera.project(center);
    if (!projected.visible) continue;
    const double distance = std::hypot(projected.point.x() - cursor.x(), projected.point.y() - cursor.y());
    if (distance < best_distance) {
      best_distance = distance;
      best = &object;
    }
  }
  return best;
}
}  // namespace

bool ObjectDrag::begin(const OrbitCamera& camera, const SimulatorSnapshot* snapshot, const QPointF& cursor, bool height_mode) {
  const SnapshotObject* best = pick(camera, snapshot, cursor);
  if (best == nullptr) return false;
  active_ = true;
  height_mode_ = height_mode;
  id_ = best->id;
  x_ = best->pose.x;
  y_ = best->pose.y;
  z_ = best->z;
  yaw_ = best->pose.theta;
  return true;
}

bool ObjectDrag::rotate_at(const OrbitCamera& camera, const SimulatorSnapshot* snapshot, const QPointF& cursor, double delta) {
  if (!handler_) return false;
  if (!active_) {
    const SnapshotObject* best = pick(camera, snapshot, cursor);
    if (best == nullptr) return false;
    handler_(best->id, best->pose.x, best->pose.y, best->z, best->pose.theta + delta);
    return true;
  }
  yaw_ += delta;
  handler_(id_, x_, y_, z_, yaw_);
  return true;
}

void ObjectDrag::drag(const OrbitCamera& camera, const QPointF& cursor, double dy_pixels) {
  if (!active_ || !handler_) return;
  if (height_mode_) {
    // Alt+Shift: 커서 상하 움직임으로 높이만 바꾼다. 위로 올리면 z 증가.
    z_ = std::clamp(z_ - dy_pixels * 0.0015, 0.0, 1.0);
    handler_(id_, x_, y_, z_, yaw_);
    return;
  }
  double x = 0.0, y = 0.0;
  if (camera.cursor_on_plane(cursor, z_, x, y)) {
    x_ = x;
    y_ = y;
    handler_(id_, x, y, z_, yaw_);
  }
}

void ObjectDrag::end() {
  active_ = false;
  height_mode_ = false;
  id_ = -1;
}

}  // namespace srf_simulator
