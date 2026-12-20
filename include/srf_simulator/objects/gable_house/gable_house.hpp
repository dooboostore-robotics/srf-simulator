#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 집 (고정): 벽 (칠한 벽 · 벽돌 — seed) + 걸레받이 + 창 (앞 하나 · 뒤 둘 · 옆 둘) + 현관 문 (앞 · −y, 문 자리 왼쪽 · 오른쪽 seed)
//   지붕: 박공 (삼각 벽 달린 맞배) 또는 우진 (네 면이 비탈). 굴뚝 · 현관 차양 · 덧문 (창 옆 짙은 초록) 은 seed 로 있다 · 없다. 색 · 기와 색도 seed 로.
//   벽 (상자) 과 지붕 아래 빈 자리 (지붕 상자) 가 부딪힌다. 높이는 wall_height 까지 벽 · rise 만큼 마루
class GableHouse final : public Solid {
 public:
  explicit GableHouse(double width = 2.0, double depth = 1.6, double wall_height = 1.2, double rise = 0.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "gable_house"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double wall_height, double rise, unsigned seed);
};

}  // namespace srf_simulator
