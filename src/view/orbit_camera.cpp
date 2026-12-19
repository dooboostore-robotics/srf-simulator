#include "srf_simulator/view/orbit_camera.hpp"

#include <QVector4D>

#include <algorithm>
#include <cmath>

namespace srf_simulator {

void OrbitCamera::reset() {
  yaw_ = -1.0;
  pitch_ = 1.0;
  distance_ = 7.0;
  target_ = QVector3D(0.0F, 0.0F, 0.1F);
  follow_ = true;
  follow_target_ = target_;
}

void OrbitCamera::set_distance(double distance) { distance_ = std::clamp(distance, 0.4, 40.0); }

void OrbitCamera::set_view(double yaw, double pitch, double distance) {
  yaw_ = yaw;
  pitch_ = std::clamp(pitch, 0.08, 1.5);
  set_distance(distance);
}

void OrbitCamera::zoom(double wheel_delta) { distance_ = std::clamp(distance_ * std::exp(-wheel_delta / 600.0), 0.4, 40.0); }

void OrbitCamera::orbit(double dx_pixels, double dy_pixels) {
  yaw_ -= dx_pixels * 0.008;
  pitch_ = std::clamp(pitch_ + dy_pixels * 0.008, 0.08, 1.5);
}

void OrbitCamera::pan(double dx_pixels, double dy_pixels) {
  const double scale = distance_ * 0.0016;
  const QVector3D right(static_cast<float>(-std::sin(yaw_)), static_cast<float>(std::cos(yaw_)), 0.0F);
  const QVector3D forward(static_cast<float>(-std::cos(yaw_)), static_cast<float>(-std::sin(yaw_)), 0.0F);
  // 화면을 잡고 끄는 방향과 같은 쪽으로 월드가 움직이도록 한다.
  // 좌우는 기존 부호가 맞고, 상하는 반전돼 있어 y 성분만 뒤집는다.
  target_ -= right * static_cast<float>(dx_pixels * scale);
  target_ += forward * static_cast<float>(dy_pixels * scale);
  if (follow_) follow_target_ = target_;
}

void OrbitCamera::set_follow(bool follow) {
  follow_ = follow;
  if (follow_) follow_target_ = target_;
}

void OrbitCamera::track(const QVector3D& robot) {
  if (!follow_) return;
  follow_target_ += (robot - follow_target_) * 0.12F;
  target_ = follow_target_;
}

void OrbitCamera::update(int width, int height) {
  width_ = std::max(1, width);
  height_ = std::max(1, height);
  const double cp = std::cos(pitch_);
  const double sp = std::sin(pitch_);
  eye_ = target_ + QVector3D(static_cast<float>(cp * std::cos(yaw_)), static_cast<float>(cp * std::sin(yaw_)), static_cast<float>(sp)) *
                       static_cast<float>(distance_);
  QMatrix4x4 view;
  view.lookAt(eye_, target_, QVector3D(0.0F, 0.0F, 1.0F));
  QMatrix4x4 projection;
  projection.perspective(58.0F, static_cast<float>(width_) / static_cast<float>(height_), 0.03F, 250.0F);
  matrix_ = projection * view;
}

OrbitCamera::Projected OrbitCamera::project(const QVector3D& point) const {
  const QVector4D clip = matrix_ * QVector4D(point, 1.0F);
  if (clip.w() <= 1e-6F) return {QPointF{}, false};
  const QVector3D ndc = clip.toVector3D() / clip.w();
  if (ndc.z() < -1.0F || ndc.z() > 1.0F) return {QPointF{}, false};
  return {QPointF((ndc.x() + 1.0F) * 0.5F * static_cast<float>(width_), (1.0F - ndc.y()) * 0.5F * static_cast<float>(height_)), true};
}

bool OrbitCamera::cursor_on_plane(const QPointF& cursor, double z, double& x, double& y) const {
  bool invertible = false;
  const QMatrix4x4 inverse = matrix_.inverted(&invertible);
  if (!invertible || width_ <= 0 || height_ <= 0) return false;
  const float ndc_x = static_cast<float>(2.0 * cursor.x() / static_cast<double>(width_) - 1.0);
  const float ndc_y = static_cast<float>(1.0 - 2.0 * cursor.y() / static_cast<double>(height_));
  QVector4D near_world = inverse * QVector4D(ndc_x, ndc_y, -1.0F, 1.0F);
  QVector4D far_world = inverse * QVector4D(ndc_x, ndc_y, 1.0F, 1.0F);
  if (std::abs(near_world.w()) < 1e-6F || std::abs(far_world.w()) < 1e-6F) return false;
  near_world /= near_world.w();
  far_world /= far_world.w();
  const QVector3D direction = far_world.toVector3D() - near_world.toVector3D();
  if (std::abs(direction.z()) < 1e-6F) return false;
  const float t = (static_cast<float>(z) - near_world.z()) / direction.z();
  const QVector3D point = near_world.toVector3D() + direction * t;
  x = point.x();
  y = point.y();
  return true;
}

}  // namespace srf_simulator
