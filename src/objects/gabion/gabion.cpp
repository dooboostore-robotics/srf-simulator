#include "srf_simulator/objects/gabion/gabion.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

Gabion::Gabion(double length, double depth, double height, unsigned seed) : Solid(worn(make_parts(length, depth, height, seed), seed, Wear::metal()), 400.0) {}

// seed 로 정하는 것: 철망 칸 (4 · 6 · 8 줄) · 단 (1 단 · 2 단 — 위 단은 짧고 안쪽으로 물러선다) · 윗면 (흙 · 돌 덮개 · 맨 철망) · 모서리 철 기둥 (있음 · 없음) · 돌 크기
// 발자국은 length × depth 안 (위 단은 그 안쪽), 몸은 단마다 상자 (부딪힘)
std::vector<SolidPart> Gabion::make_parts(double length, double depth, double height, unsigned seed) {
  Variation v(seed);
  const int rows = std::array<int, 3>{4, 6, 8}[static_cast<std::size_t>(v.pick(3))];
  const int tiers = v.pick(2) + 1;
  const int top = v.pick(3);  // 0 흙 · 1 돌 덮개 · 2 맨 철망
  const bool posts = v.chance(0.5);
  const double stone_scale = v.uniform(0.85, 1.2);  // 돌 크기 (이 망태에 든 돌이 크다 · 잘다)
  const Color wire{0.55, 0.56, 0.58};
  const double low = tiers == 2 ? height * 0.6 : height;  // 아래 단 높이
  // 한 단: 숨은 몸 (부딪힘) · 앞 · 뒤 철망 · 면에 보이는 돌들 (속은 보이지 않으니 겉만 채운다)
  std::vector<SolidPart> parts;
  const auto cage = [&](double hx, double yc, double hy, double z0, double z1) {
    parts.push_back(hidden(box(0, yc, hx, hy, z0, z1 - z0, wire)));
    for (const double side : {-1.0, 1.0}) {
      for (int r = 0; r <= rows; ++r) {  // 가로 철사
        const double z = z0 + (z1 - z0) * r / rows;
        parts.push_back(mesh_part(srf_simulator::sweep({{-hx, yc + side * hy, z}, {hx, yc + side * hy, z}}, srf_simulator::circle_section(0.004, 6), {0, 0, 1}), 0, 0, 0, wire)
                            .with({"brushed_metal", 0.1, 0.6}).metal());
      }
      for (double x = -hx; x <= hx + 1e-6; x += 0.15) {  // 세로 철사
        parts.push_back(mesh_part(srf_simulator::sweep({{x, yc + side * hy, z0}, {x, yc + side * hy, z1}}, srf_simulator::circle_section(0.004, 6), {1, 0, 0}), 0, 0, 0, wire)
                            .with({"brushed_metal", 0.1, 0.6}).metal());
      }
      for (double z = z0 + 0.06; z < z1 - 0.04; z += 0.09 * stone_scale) {
        for (double x = -hx + 0.06; x < hx - 0.04; x += v.uniform(0.08, 0.12) * stone_scale) {
          const double r = v.uniform(0.04, 0.065) * stone_scale;
          parts.push_back(mesh_part(srf_simulator::lumpy_sphere(r, 0.35, v.pick(100000), 6), x, yc + side * (hy - r * 1.35), z + v.uniform(-0.02, 0.02),
                                    v.shade({0.6, 0.58, 0.54}, 0.18), v.uniform(0.0, 6.28))
                              .with({"gravel", 0.15, 0.1}));
        }
      }
    }
  };
  cage(length / 2.0, 0.0, depth / 2.0, 0.0, low);
  // 위 단: 짧고 안쪽으로 물러선 망태 (앞 · 뒤 철망 · 돌 모두)
  const double top_hx = tiers == 2 ? length / 2.0 - 0.2 : length / 2.0, top_yc = tiers == 2 ? -depth * 0.1 : 0.0, top_hy = tiers == 2 ? depth * 0.4 : depth / 2.0;
  if (tiers == 2) cage(top_hx, top_yc, top_hy, low, height);
  if (posts) {  // 모서리 철 기둥 (아래 단 모서리, 망과 같은 철)
    for (const double x : {-length / 2.0, length / 2.0}) {
      for (const double y : {-depth / 2.0, depth / 2.0}) parts.push_back(cyl(x - (x > 0 ? 0.01 : -0.01), y, 0.008, 0.0, low, wire, false).with({"brushed_metal", 0.1, 0.6}).metal());
    }
  }
  // 윗면
  const double top_z = tiers == 2 ? height : low;
  if (top == 0) {  // 흙
    parts.push_back(box(0, top_yc, top_hx - 0.02, top_hy - 0.02, top_z - 0.03, 0.03, {0.9, 0.88, 0.85}, false).with({"soil", 0.6, 0.05}));
  } else if (top == 1) {  // 돌 덮개: 흙 대신 눈에 띄는 돌 조각들
    for (int i = 0, n = 6 + v.pick(6); i < n; ++i) {
      const double x = v.uniform(-top_hx + 0.1, top_hx - 0.1), y = top_yc + v.uniform(-top_hy + 0.1, top_hy - 0.1);
      parts.push_back(mesh_part(srf_simulator::lumpy_sphere(v.uniform(0.04, 0.07) * stone_scale, 0.3, v.pick(100000), 6), x, y, top_z + 0.01, v.shade({0.62, 0.6, 0.56}, 0.15))
                          .with({"gravel", 0.2, 0.1}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
