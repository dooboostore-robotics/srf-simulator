#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 콘크리트 원기둥 + 아래 받침 띠
class Pillar final : public Solid {
 public:
  explicit Pillar(double pillar_radius = 0.25, double pillar_height = 2.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "pillar"; }

 private:
  static std::vector<SolidPart> make_parts(double pillar_radius, double pillar_height);
};

}  // namespace srf_simulator
