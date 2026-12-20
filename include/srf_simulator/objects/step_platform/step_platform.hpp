#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 단상과 계단: 둥근 모서리 단상 + 앞 (−y) 낮은 계단 1 ~ 3 단. seed 로 단 수 · 계단 코 (금속 띠 · 없음) · 뒤 난간 · 바닥 (카펫 · 나무 · 타일) · 깨진 모서리 · 닳은 자리가 다르다
class StepPlatform final : public Solid {
 public:
  explicit StepPlatform(double width = 8.0, double depth = 3.0, double height = 0.3, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "step_platform"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double height, unsigned seed);
};

}  // namespace srf_simulator
