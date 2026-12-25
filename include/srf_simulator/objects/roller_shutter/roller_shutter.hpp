#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 셔터 문 (벽에 붙는다, +x 쪽에서 본다): 골진 쇠 살 · 양옆 레일과 빗금 띠 · 위의 감는 통 · 아래 손잡이 판. open = 올린 비율 0 – 1. 원점 = 문 바닥 가운데, 폭이 y. seed 로 칠 · 찌그러진 살이 다르다
class RollerShutter final : public Solid {
 public:
  explicit RollerShutter(double width = 2.5, double height = 3.5, double open = 0.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "roller_shutter"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double height, double open, unsigned seed);
};

}  // namespace srf_simulator
