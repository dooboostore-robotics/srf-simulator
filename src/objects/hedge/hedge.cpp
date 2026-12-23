#include "srf_simulator/objects/hedge/hedge.hpp"

#include <algorithm>
#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Hedge::Hedge(double length, double height, double thickness, unsigned seed)
    : Solid(worn(make_parts(length, height, thickness, seed), seed, Wear::soft()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> Hedge::make_parts(double length, double height, double thickness, unsigned seed) {
  Variation v(seed);
  const int kind = v.pick(4);
  const double hy = thickness / 2.0;
  const Color leaf = v.shade({0.7, 0.9, 0.7}, 0.08);
  std::vector<SolidPart> parts;
  // 가로 한 줄 (x 가운데 cx · 길이 len) 을 높이 h 짜리 벽으로
  const auto run = [&](double cx, double len, double h) {
    parts.push_back(box(cx, 0, len / 2.0, hy, 0.0, h, leaf).with({"leaves", 0.4, 0.05}));
  };
  if (kind == 0) {  // 곧은 벽
    run(0, length, height);
  } else if (kind == 1) {  // 가운데가 빈 벽: 문 자리 (빈틈) 가 둘 · 셋
    const int n = 2 + v.pick(2);
    const double gap = 0.7;
    const double seg = (length - gap * (n - 1)) / n;
    for (int i = 0; i < n; ++i) run(-length / 2.0 + seg / 2.0 + i * (seg + gap), seg, height);
  } else if (kind == 2) {  // 공 모양 덩이를 얹은 벽 (다듬은 나무): 몸통 70 % + 둥근 덩이
    const double body = 0.7 * height, radius = 1.2 * hy;  // 덩이는 벽보다 조금 넓다
    run(0, length, body);
    const int balls = std::max(2, static_cast<int>(length / 0.9));
    for (int i = 0; i < balls; ++i) {
      const double x = -length / 2.0 + (i + 0.5) * length / balls;
      parts.push_back(mesh_part(lumpy_sphere(radius, 0.12, seed + static_cast<unsigned>(i)), x, 0, body + radius * 0.6, v.shade({0.45, 0.75, 0.4}, 0.06))
                          .with({"leaves", 0.4, 0.05}));
    }
  } else {  // 높이가 들쭉날쭉한 벽 (가지치기 자리마다 높이가 다르다)
    const double seg = std::clamp(length / 8.0, 0.9, 1.6);
    const int n = std::max(1, static_cast<int>(std::round(length / seg)));
    for (int i = 0; i < n; ++i) {
      const double len = length / n;
      run(-length / 2.0 + (i + 0.5) * len, len, height * v.uniform(0.7, 1.0));
    }
  }
  // 꽃 (seed 로 절반쯤): 윗면에 흩어진 작은 공 — 부딪히지 않는다
  if (v.pick(2) == 1) {
    const Color flower_colors[] = {{0.97, 0.95, 0.9}, {0.95, 0.55, 0.7}, {0.98, 0.85, 0.3}};
    const Color flower = flower_colors[v.pick(3)];
    const int count = static_cast<int>(length * 12.0);
    for (int i = 0; i < count; ++i) {
      parts.push_back(sphere(v.uniform(-length / 2.0, length / 2.0), v.uniform(-hy * 0.8, hy * 0.8), 0.012, height + 0.004, flower, false).rough(roughness::kLeaf));
    }
  }
  return parts;
}

}  // namespace srf_simulator
