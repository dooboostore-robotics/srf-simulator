#include "srf_simulator/objects/brick_wall/brick_wall.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

BrickWall::BrickWall(double length, double thickness, double wall_height, unsigned seed)
    : Solid(worn(make_parts(length, thickness, wall_height, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

// seed 로 정하는 것: 쌓기 방식 (런닝 · 잉글리시 · 플레미시 근사 — 그림 3 장) · 꼭대기 (캡 돌 · 맨 벽돌) · 끝 기둥 (있음 · 없음) · 이 빠진 자리 (0 ~ 3 곳)
// 벽돌 한 장이 0.2 × 0.065 m 라 그림 한 장 (0.4 m) 이 두 벽돌 × 여섯 줄 — 색 차이는 그림 안에 있고, 벽마다 밝기를 조금 흔든다
std::vector<SolidPart> BrickWall::make_parts(double length, double thickness, double wall_height, unsigned seed) {
  Variation v(seed);
  const char* bond[] = {"brick.png", "brick_english.png", "brick_flemish.png"};
  const std::string texture = bond[v.pick(3)];
  const bool cap = v.chance(0.5), piers = v.chance(0.4);
  const int chips = v.pick(4);
  const Color brick = v.shade({0.95, 0.92, 0.9}, 0.04);
  std::vector<SolidPart> parts{box(0, 0, length / 2.0, thickness / 2.0, 0.0, wall_height, brick).with({texture, 0.4, 0.05})};
  if (cap) {  // 캡 돌 (콘크리트 덮개, 벽과 같은 두께 — 발자국이 벽 두께를 넘지 않는다)
    parts.push_back(box(0, 0, length / 2.0, thickness / 2.0, wall_height, 0.03, {0.78, 0.77, 0.75}).with({"concrete_1", 1.0, 0.1}));
  }
  if (piers) {  // 끝 기둥: 양끝 한 뼘 폭의 덩이 (벽 두께 그대로)
    for (const double x : {-length / 2.0 + 0.08, length / 2.0 - 0.08}) {
      parts.push_back(box(x, 0, 0.08, thickness / 2.0, 0.0, wall_height + (cap ? 0.03 : 0.0), brick).with({texture, 0.4, 0.05}));
    }
  }
  // 이 빠진 자리 (꼭대기 모서리): 안의 어두운 속이 드러난다 (그리기만)
  for (int i = 0; i < chips; ++i) {
    const double x = v.uniform(-length / 2.0 + 0.3, length / 2.0 - 0.3), w = v.uniform(0.08, 0.16), h = v.uniform(0.05, 0.1);
    const double side = v.chance(0.5) ? 1.0 : -1.0;
    SolidPart hole = box(x, side * (thickness / 2.0 + 0.001), w, 0.001, wall_height - h, h, {0.25, 0.23, 0.22}, false);
    hole.sensed = false;
    parts.push_back(hole.with({"concrete_1", 1.0, 0.05}));
  }
  return parts;
}

}  // namespace srf_simulator
