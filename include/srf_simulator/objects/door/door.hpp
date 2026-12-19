#pragma once
#include <string>

#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 경첩 달린 여닫이 문: 문틀 (고정, 벽 사이 개구부에 맞춘다) + 문짝 (3D 물리 경첩 관절 — 로봇이 밀면 열리고, 도어클로저 스프링이 천천히 닫는다).
//   개구부 가운데가 오브젝트 자리, 폭 width 가 x 방향. 경첩은 −x 쪽, 문은 +y 쪽으로 열린다. seed 로 문짝 나무결 · 색 · 손잡이 · 흠집이 다르다
class Door final : public Solid {
 public:
  explicit Door(double width = 0.95, double door_height = 2.1, double wall_thickness = 0.12, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "door"; }

  void tick(double time, double dt) override;
  void visuals(std::vector<srf_simulator::RobotVisual>& out) const override;
  [[nodiscard]] double opening() const { return opening_; }  // 문짝이 열린 각 (rad)

 private:
  static std::vector<SolidPart> make_parts(double width, double door_height, double wall_thickness, unsigned seed);
  void attach_leaf(srf_simulator::Physics& physics);

  double width_, height_, thickness_;
  unsigned seed_;
  std::string leaf_body_, hinge_;
  std::vector<srf_simulator::RobotVisual> leaf_visuals_;  // 문짝 기준 (경첩 축이 원점)
  srf_engine::msgs::Transform leaf_pose_{{0, 0, 0}, {0, 0, 0, 1}};
  double opening_ = 0.0;
};

}  // namespace srf_simulator
