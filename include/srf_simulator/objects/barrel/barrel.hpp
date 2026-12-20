#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 강철 드럼통 (파란 칠): 몸통 + 테 둘 + 윗 테두리 · 뚜껑 + 마개. 밀면 움직인다
class Barrel final : public Solid {
 public:
  explicit Barrel(double barrel_radius = 0.3, double barrel_height = 1.1, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "barrel"; }

 private:
  static std::vector<SolidPart> make_parts(double barrel_radius, double barrel_height, unsigned seed);
};

}  // namespace srf_simulator
