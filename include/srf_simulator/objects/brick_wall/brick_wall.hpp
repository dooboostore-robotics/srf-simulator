#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 벽돌 벽 (고정, 길이가 x): 붉은 벽돌 판. seed 로 쌓기 방식 (런닝 · 잉글리시 · 플레미시 근사) · 캡 돌 · 끝 기둥 · 이 빠진 자리 · 벽돌 색이 다르다
class BrickWall final : public Solid {
 public:
  explicit BrickWall(double length = 2.0, double thickness = 0.1, double wall_height = 0.5, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "brick_wall"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double thickness, double wall_height, unsigned seed);
};

}  // namespace srf_simulator
