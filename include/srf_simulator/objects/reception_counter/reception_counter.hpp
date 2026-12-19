#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 흰 접수대: 둥근 모서리 몸체 + 원목 상판 (seed 로 크기 · 색 · 앞면 흠집)
class ReceptionCounter final : public Solid {
 public:
  explicit ReceptionCounter(double length = 3.0, double depth = 0.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "reception_counter"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double depth, unsigned seed);
};

}  // namespace srf_simulator
