#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 빌딩 (고정): 창이 줄지은 벽 (window_facade 그림 — 0.5 m 마다 창 하나), 아래 1층 어두운 띠, 옥상 난간 (네 면) 과 실외기 몇 개.
//   모양 4 가지 (seed): 곧은 상자 · 계단식 (위가 안으로 들어간 것) · ㄱ 자 (두 덩이) · 왕관 (꼭대기가 좁고 안테나). 발자국은 width × depth 안.
class TowerBlock final : public Solid {
 public:
  explicit TowerBlock(double width = 1.4, double depth = 1.4, double height = 5.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "tower_block"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double height, unsigned seed);
};

}  // namespace srf_simulator
