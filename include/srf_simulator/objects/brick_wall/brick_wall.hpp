#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 벽돌 벽 (고정, 길이가 x): 붉은 벽돌 (런닝 본드 · 줄눈) 판. seed 로 벽돌 색 · 긁힘 · 이 빠진 자리가 다르다 (양쪽 면)
class BrickWall final : public Solid {
 public:
  explicit BrickWall(double length = 2.0, double thickness = 0.1, double wall_height = 0.5, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "brick_wall"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double thickness, double wall_height, unsigned seed);
};

}  // namespace srf_simulator
