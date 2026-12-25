#pragma once
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 문: 벽 개구부 (폭 width · 높이 door_height · 벽 두께 wall_thickness) 에 맞춘 문틀 (고정) + 문짝. 개구부 가운데가 오브젝트 자리, width 가 x 방향.
//   seed 로 문 종류가 정해진다 — 미닫이 (고정 판 + 레일) · 외여닫이 (경첩 왼쪽 · 오른쪽) · 쌍여닫이 (경첩 둘, 가운데서 만남).
//   문짝마다 마감 (나무결 · 흰 도장 · 철판) · 패널 (평평 · 4 패널) · 손잡이 (레버 · 세로 바 · 누름판 · 노브) · 발판판 · 유리 (창 · 전면 유리) 가 다르고,
//   문틀도 (평평 · 몰딩 · 철제) 가 다르다.
//   여닫이 문짝은 경첩 관절 (3D 물리): 로봇이 밀면 열리고 도어클로저가 천천히 닫는다. 쉬는 자리 (열린 각) 도 seed 로 닫힘 · 살짝 · 반쯤 · 크게 열림 중 하나.
//   열린 문짝 모양은 관절 각을 따라가고 (충돌 몸도 같이 간다), 문짝이 열릴 때 문틀 안으로 들어가지 않는다 (경첩은 개구부 가장자리 안쪽에 있다).
class Door final : public Solid {
 public:
  enum class Style { Sliding, SwingLeft, SwingRight, Double };

  explicit Door(double width = 0.95, double door_height = 2.1, double wall_thickness = 0.12, unsigned seed = 0);
  // 종류 · 쉬는 자리 열린 각 (rad, 0 = 닫힘) 을 직접 정한다 (마감 · 손잡이 … 는 seed): 월드가 길을 막지 않게 문을 놓을 때
  Door(double width, double door_height, double wall_thickness, unsigned seed, Style style, double open_angle);
  [[nodiscard]] std::string kind() const override { return "door"; }
  [[nodiscard]] Style style() const { return style_; }

  [[nodiscard]] ObjectConfig config() const override {
    if (!from_file()) throw std::runtime_error("door: 코드로 놓은 문은 파일로 못 적는다 (물건 파일 door.yaml 로 놓는다)");
    return Solid::config();
  }
  void detach(srf_simulator::Physics& physics) override;
  void tick(double time, double dt) override;
  void visuals(std::vector<srf_simulator::RobotVisual>& out) const override;
  [[nodiscard]] double opening() const { return leaf_angles_.empty() ? 0.0 : leaf_angles_.front(); }  // 첫 문짝이 열린 각 (rad)

  struct Plan;  // seed 로 정한 종류 · 마감 · 손잡이 (door.cpp)

 private:
  Door(double width, double door_height, double wall_thickness, unsigned seed, const Plan& plan);
  struct Leaf {
    double hinge_x;  // 경첩 축 자리 (오브젝트 기준 x)
    double side;     // +1 = 왼쪽 경첩 (문짝은 +x 로 뻗는다), −1 = 오른쪽 경첩 (−x 로 뻗는다)
    double length;   // 문짝 길이
  };
  static std::vector<SolidPart> make_parts(double width, double door_height, double wall_thickness, const Plan& plan);
  void attach_leaves(srf_simulator::Physics& physics);
  void moved() override;
  [[nodiscard]] double leaf_yaw(std::size_t i) const;  // 문짝 몸의 월드 방향 (쉬는 자리)

  Style style_;
  double width_, height_, thickness_;
  double rest_angle_ = 0.0;
  std::vector<Leaf> leaves_;
  std::vector<std::string> leaf_bodies_, hinges_;
  std::vector<mjsBody*> leaf_holders_;
  std::vector<srf_simulator::RobotVisual> leaf_visuals_;  // 문짝 한 장 기준 (경첩 축이 원점 · 문짝은 +x 로 뻗는다)
  std::vector<double> leaf_angles_;
};

}  // namespace srf_simulator
