#pragma once

#include <QMatrix4x4>
#include <QPointF>
#include <QVector3D>

namespace srf_simulator {

// 진실 화면의 시점: 목표점을 중심으로 도는 (orbit) 카메라. 로봇을 따라가거나 (follow) 손으로 옮길 수 있다.
// 행렬은 OpenGL 규약 (클립 z ∈ [-1, 1]) 이다 — GPU 렌더러가 백엔드별 보정을 곱한다.
class OrbitCamera {
 public:
  struct Projected {
    QPointF point;
    bool visible = false;
  };

  OrbitCamera() { reset(); }

  void reset();  // 기본 시점으로, 로봇 따라가기를 켠다
  void set_distance(double distance);
  void set_view(double yaw, double pitch, double distance);  // 시점을 직접 정한다 (rad, rad, m)
  void zoom(double wheel_delta);                 // 마우스 휠 angleDelta().y()
  void orbit(double dx_pixels, double dy_pixels);  // 왼쪽 드래그
  void pan(double dx_pixels, double dy_pixels);    // 오른쪽 · 가운데 드래그
  void set_follow(bool follow);
  [[nodiscard]] bool following() const { return follow_; }
  void track(const QVector3D& robot);  // 따라가기가 켜져 있으면 목표를 부드럽게 로봇 쪽으로 옮긴다

  void update(int width, int height);  // 크기에 맞춰 행렬 · 눈 위치를 다시 계산한다
  [[nodiscard]] const QMatrix4x4& matrix() const { return matrix_; }
  [[nodiscard]] const QVector3D& eye() const { return eye_; }
  [[nodiscard]] int width() const { return width_; }
  [[nodiscard]] int height() const { return height_; }

  [[nodiscard]] Projected project(const QVector3D& point) const;
  // 커서를 z 높이의 월드 평면으로 역투영한다 (Alt+드래그 이동)
  [[nodiscard]] bool cursor_on_plane(const QPointF& cursor, double z, double& x, double& y) const;

 private:
  double yaw_ = -1.0;
  double pitch_ = 1.0;
  double distance_ = 7.0;
  QVector3D target_{0.0F, 0.0F, 0.1F};
  QVector3D follow_target_{0.0F, 0.0F, 0.1F};
  bool follow_ = true;
  QMatrix4x4 matrix_;
  QVector3D eye_;
  int width_ = 1;
  int height_ = 1;
};

}  // namespace srf_simulator
