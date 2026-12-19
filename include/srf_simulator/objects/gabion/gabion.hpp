#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 돌망태 화단: 철망 틀 안에 크기 · 모양 · 색이 다른 돌이 가득 (seed). 위에 흙
class Gabion final : public Solid {
 public:
  explicit Gabion(double length = 1.8, double depth = 0.5, double height = 0.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "gabion"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double depth, double height, unsigned seed);
};

}  // namespace srf_simulator
