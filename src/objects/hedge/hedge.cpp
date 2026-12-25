#include "srf_simulator/objects/hedge/hedge.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/fittings.hpp"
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
  Variation look(seed * 7919U + 5U);
  fittings::Pile leaves;
  // 가로 한 줄 (x 가운데 cx · 길이 len) 을 높이 h 짜리 벽으로
  std::vector<std::array<double, 2>> walls;
  const auto run = [&](double cx, double len, double h) {
    walls.push_back({cx - len / 2.0, cx + len / 2.0});
    const double wave = look.uniform(0.0, 6.0);
    parts.push_back(hidden(box(cx, 0, len / 2.0, hy, 0.0, h, leaf)));
    parts.push_back(mesh_part(fittings::pad(len / 2.0, hy, h / 2.0, std::min(0.05, 0.4 * hy), std::max(0.09, length / 40.0), [&](Vec3f p) {  // 깎은 면이 울퉁불퉁하다
                      const double k = 0.018 * (std::sin(9.0 * p[0] + wave) * std::cos(11.0 * p[2] + wave) + 0.6 * std::sin(23.0 * p[0] + 17.0 * p[2]));
                      return Vec3f{p[0], p[1] * (1.0 - 0.02 / hy) + (p[1] > 0 ? k : -k), p[2] + (p[2] > 0 ? k - 0.012 : 0.0)};
                    }), cx, 0, h / 2.0, leaf).with({"leaves", 0.4, 0.05}));
    const int count = static_cast<int>(420.0 * len / length);  // 겉에서 삐져나온 잎: 두 옆면과 윗면에 넓이만큼
    for (int i = 0; i < count; ++i) {
      const double x = cx + look.uniform(-0.5, 0.5) * len, side = look.chance(0.5) ? 1.0 : -1.0, size = look.uniform(0.045, 0.075);
      if (look.uniform(0.0, 2.0 * h + 2.0 * hy) < 2.0 * hy) leaves.add(fittings::leaf(size, 0.5 * size, 0.01, 2), x, look.uniform(-hy, hy), h - 0.015, look.uniform(0.0, 6.28), -look.uniform(0.3, 1.2));
      else leaves.add(fittings::leaf(size, 0.5 * size, 0.015, 2), x, side * (hy - 0.022), look.uniform(0.03, h), side * 1.5708 + look.uniform(-0.9, 0.9), -look.uniform(-0.2, 0.9));
    }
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
      parts.push_back(mesh_part(lumpy_sphere(radius, 0.12, seed + static_cast<unsigned>(i), 6), x, 0, body + radius * 0.6, v.shade({0.45, 0.75, 0.4}, 0.06))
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
  SolidPart tips = leaves.part({leaf[0] * 0.62, leaf[1] * 0.72, leaf[2] * 0.5}, {"leaves", 0.4, 0.05});
  tips.mesh = warped(*tips.mesh, [&](Vec3f p) { return Vec3f{std::clamp(p[0], -length / 2.0 - 0.015, length / 2.0 + 0.015), std::clamp(p[1], -hy - 0.018, hy + 0.018), p[2]}; });  // 적힌 크기에서 2 cm 안
  parts.push_back(tips);
  // 꽃 (seed 로 절반쯤): 윗면에 흩어진 작은 공 — 부딪히지 않는다
  if (v.pick(2) == 1) {
    const Color flower_colors[] = {{0.97, 0.95, 0.9}, {0.95, 0.55, 0.7}, {0.98, 0.85, 0.3}};
    const Color flower = flower_colors[v.pick(3)];
    fittings::Pile flowers;
    const int count = static_cast<int>(length * 12.0);
    for (int i = 0; i < count; ++i) {
      const double x = v.uniform(-length / 2.0, length / 2.0), y = v.uniform(-hy * 0.8, hy * 0.8);
      if (std::none_of(walls.begin(), walls.end(), [&](const auto& w) { return x > w[0] && x < w[1]; })) continue;  // 빈틈 위에는 안 핀다
      flowers.add(lumpy_sphere(0.014, 0.2, seed + static_cast<unsigned>(i), 3), x, y, (kind == 2 ? 0.7 * height : height) + 0.008);
    }
    parts.push_back(flowers.part(flower).rough(roughness::kLeaf));
  }
  return parts;
}

}  // namespace srf_simulator
