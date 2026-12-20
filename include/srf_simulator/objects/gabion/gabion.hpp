#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 돌망태 화단: 철망 틀 안에 크기 · 모양 · 색이 다른 돌이 가득 (seed). seed 로 철망 칸 수 · 1 단 · 2 단 (위 단은 안쪽으로 물러섬) · 윗면 (흙 · 돌 덮개 · 맨 철망) · 모서리 철 기둥이 다르다
class Gabion final : public Solid {
 public:
  explicit Gabion(double length = 1.8, double depth = 0.5, double height = 0.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "gabion"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double depth, double height, unsigned seed);
};

}  // namespace srf_simulator
