#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장판 이음줄 격자 (넓이 width × depth, 천장). seed 로 격자 간격 · 바 단면 (T 바 · 얇은 바 · 얇은 판) · 가장자리 몰딩이 다르다
class CeilingGrid final : public Solid {
 public:
  explicit CeilingGrid(double width = 22.0, double depth = 14.0, double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ceiling_grid"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double level, unsigned seed);
};

}  // namespace srf_simulator
