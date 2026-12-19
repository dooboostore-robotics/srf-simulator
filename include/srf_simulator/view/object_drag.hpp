#pragma once

#include <QPointF>

#include <functional>

#include "srf_simulator/snapshot.hpp"
#include "srf_simulator/view/orbit_camera.hpp"

namespace srf_simulator {

// Alt+드래그로 월드의 물체 (퍽 · 가구) 를 집어 옮긴다. Alt+Shift 는 높이만 바꾸고, Alt+휠은 커서 아래 물체를 돌린다.
//   옮기는 일 자체는 호출한 쪽이 넘긴 핸들러가 한다 (시뮬레이션 스레드로 보낸다) — 여기는 집기 · 커서 → 월드 좌표만 맡는다.
class ObjectDrag {
 public:
  using MoveHandler = std::function<void(int id, double x, double y, double z, double yaw)>;

  void set_handler(MoveHandler handler) { handler_ = std::move(handler); }
  [[nodiscard]] bool active() const { return active_; }

  // 커서 근처의 물체를 집는다 (그리퍼가 든 물체는 건드리지 않는다). 집었으면 true
  bool begin(const OrbitCamera& camera, const SimulatorSnapshot* snapshot, const QPointF& cursor, bool height_mode);
  void drag(const OrbitCamera& camera, const QPointF& cursor, double dy_pixels);
  void end();
  // Alt+휠: 커서 아래 물체를 delta (rad) 만큼 돌린다. 돌렸으면 true
  bool rotate_at(const OrbitCamera& camera, const SimulatorSnapshot* snapshot, const QPointF& cursor, double delta);

 private:
  MoveHandler handler_;
  bool active_ = false;
  bool height_mode_ = false;
  int id_ = -1;
  double x_ = 0.0, y_ = 0.0, z_ = 0.0, yaw_ = 0.0;
};

}  // namespace srf_simulator
