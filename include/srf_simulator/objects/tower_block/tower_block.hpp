#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 빌딩 (고정): 회색 벽에 창이 줄지은 몸체 (window_facade 그림 — 0.5 m 마다 창 하나), 아래 1층 어두운 띠, 옥상 난간과 실외기 몇 개.
class TowerBlock final : public Solid {
 public:
  explicit TowerBlock(double width = 1.4, double depth = 1.4, double height = 5.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "tower_block"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double height, unsigned seed);
};

}  // namespace srf_simulator
