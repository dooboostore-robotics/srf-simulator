#include "srf_simulator/objects/brick_wall/brick_wall.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

BrickWall::BrickWall(double length, double thickness, double wall_height, unsigned seed)
    : Solid(worn(make_parts(length, thickness, wall_height, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> BrickWall::make_parts(double length, double thickness, double wall_height, unsigned seed) {
  Variation v(seed);
  // 벽돌 한 장이 0.2 × 0.065 m 라 그림 한 장 (0.4 m) 이 두 벽돌 × 여섯 줄 — 색 차이는 그림 안에 있고, 벽마다 밝기를 조금 흔든다
  return {box(0, 0, length / 2.0, thickness / 2.0, 0.0, wall_height, v.shade({0.95, 0.92, 0.9}, 0.04)).with({"brick.png", 0.4, 0.05})};
}

}  // namespace srf_simulator
