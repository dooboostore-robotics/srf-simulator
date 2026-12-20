#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장 조명판: 알루미늄 테 + 밝은 확산판 (천장)
class CeilingLight final : public Solid {
 public:
  explicit CeilingLight(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ceiling_light"; }

 private:
  static std::vector<SolidPart> make_parts(double level);
};

}  // namespace srf_simulator
