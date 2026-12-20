#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 마을 바닥 (눈에만): 한 장 (town_ground.png) — 잔디 · 보도 · 아스팔트 길 · 노란 점선 · 건널목. 가운데가 원점, 위 = 북 (+y)
class TownGround final : public Solid {
 public:
  explicit TownGround(double width = 12.0, double depth = 12.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "town_ground"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, unsigned seed);
};

}  // namespace srf_simulator
