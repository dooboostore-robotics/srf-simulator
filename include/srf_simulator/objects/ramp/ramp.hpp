#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 경사로 (고정): x 방향으로 높이가 올라가는 쐐기 (노랑 · 검정 빗금 — hazard.png). 바퀴가 부딪히는 몸은 높이 height 짜리 상자 (월드의 턱과 같다)
//   모양 4 가지 (seed): 쐐기 · 쐐기 + 난간 · 과속 방지턱 (양쪽 경사, 가운데 평평) · 쐐기 + 양옆 콘크리트 벽
class Ramp final : public Solid {
 public:
  explicit Ramp(double length = 0.6, double width = 0.4, double height = 0.10, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ramp"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double width, double height, unsigned seed);
};

}  // namespace srf_simulator
