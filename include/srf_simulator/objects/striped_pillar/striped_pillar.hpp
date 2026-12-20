#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 빨강 · 흰 줄무늬 기둥 (고정, 원기둥): 아래 받침 판 · 윗 뚜껑. 줄무늬는 둘레를 따라 되풀이 (stripes_red 그림)
class StripedPillar final : public Solid {
 public:
  explicit StripedPillar(double radius = 0.08, double height = 0.5, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "striped_pillar"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double height, unsigned seed);
};

}  // namespace srf_simulator
