#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장 조명: 알루미늄 테 + 밝은 확산판 (천장). seed 로 모양 (사각 · 긴 직사각 · 둥근 판 · 둥근 다운라이트) 과 렌즈 살이 다르다
class CeilingLight final : public Solid {
 public:
  explicit CeilingLight(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ceiling_light"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
