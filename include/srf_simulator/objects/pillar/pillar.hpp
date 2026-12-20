#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 기둥: 단면 (곧은 둥근 · 위로 가늘어짐 · 홈 파인 · 네모) · 아래 받침 (둥근 판 · 네모 · 없음) · 위 주두 (띠 · 없음) 가 seed 마다 다르다
class Pillar final : public Solid {
 public:
  explicit Pillar(double pillar_radius = 0.25, double pillar_height = 2.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "pillar"; }

 private:
  static std::vector<SolidPart> make_parts(double pillar_radius, double pillar_height, unsigned seed);
};

}  // namespace srf_simulator
