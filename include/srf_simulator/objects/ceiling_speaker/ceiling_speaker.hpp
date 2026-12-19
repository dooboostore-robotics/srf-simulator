#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장 매입 스피커: 둥근 테 + 타공 그릴 (천장)
class CeilingSpeaker final : public Solid {
 public:
  explicit CeilingSpeaker(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ceiling_speaker"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
