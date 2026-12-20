#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 낮은 둥근 의자 (보라 가죽 방석 · 세 다리). 화면에만 — 부딪히지도 광선에 맞지도 않는다 (낮아서 라이다가 지나친다)
class Stool final : public Solid {
 public:
  explicit Stool(double radius = 0.12, double height = 0.09, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "stool"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double height, unsigned seed);
};

}  // namespace srf_simulator
