#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장 연기 감지기: 둥근 흰 몸체 (회전체) + 빨간 LED (스스로 빛남). seed 로 누렇게 바랜 정도가 다르다 (천장)
class SmokeDetector final : public Solid {
 public:
  explicit SmokeDetector(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "smoke_detector"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
