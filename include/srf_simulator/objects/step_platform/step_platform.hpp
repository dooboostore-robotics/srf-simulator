#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 단상과 계단: 둥근 모서리 단상 + 앞 (−y) 낮은 계단 2단, 낡은 카펫. seed 로 계단 모서리 한두 곳이 깨져 있고 카펫이 닳은 자리가 있다
class StepPlatform final : public Solid {
 public:
  explicit StepPlatform(double width = 8.0, double depth = 3.0, double height = 0.3, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "step_platform"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double height, unsigned seed);
};

}  // namespace srf_simulator
