#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장판 이음줄: 600 mm 격자의 가는 T 바 (넓이 width × depth, 천장)
class CeilingGrid final : public Solid {
 public:
  explicit CeilingGrid(double width = 22.0, double depth = 14.0, double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ceiling_grid"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double level);
};

}  // namespace srf_simulator
