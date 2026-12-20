#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장 매입 스피커 (천장). seed 로 둥근 · 정사각 테와 그릴 무늬 (고리 · 십자 살 · 가운데 점) 가 다르다
class CeilingSpeaker final : public Solid {
 public:
  explicit CeilingSpeaker(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ceiling_speaker"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
