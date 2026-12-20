#include "srf_simulator/objects/desk/desk.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Desk::Desk(double width, double depth, std::array<double, 3> top_color, unsigned seed) : Solid(worn(make_parts(width, depth, top_color, seed), seed, Wear::furniture()), 35.0) {}

std::vector<SolidPart> Desk::make_parts(double width, double depth, std::array<double, 3> top_color, unsigned seed) {
  constexpr double kHeight = kTopHeight, kTop = 0.03;
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0;
  const Color frame{0.92, 0.92, 0.93};
  const Surface plastic{v.material("plastic", {1, 4}), 0.6, 0.45}, metal{v.material("metal", {2, 3, 4}), 0.3, 0.6};
  std::vector<SolidPart> parts{mesh_part(srf_simulator::rounded_box(hx, hy, kTop / 2.0, 0.012, 3), 0, 0, kHeight - kTop / 2.0, v.shade(top_color, 0.02)).with(plastic),
                               hidden(box(0, 0, hx, hy, kHeight - kTop, kTop, top_color))};
  // 상판 테두리 띠 (엣지밴딩): 상판 옆면을 두른 조금 다른 색 ABS 띠
  const Color band = v.shade({top_color[0] * 0.9, top_color[1] * 0.9, top_color[2] * 0.9}, 0.02);
  for (const double sy : {-1.0, 1.0}) parts.push_back(box(0, sy * (hy + 0.0008), hx - 0.01, 0.0008, kHeight - kTop + 0.002, kTop - 0.004, band, false).with({"plastic_4", 0.3, 0.5}));
  for (const double sx : {-1.0, 1.0}) parts.push_back(box(sx * (hx + 0.0008), 0, 0.0008, hy - 0.01, kHeight - kTop + 0.002, kTop - 0.004, band, false).with({"plastic_4", 0.3, 0.5}));
  // A자 다리: 양끝에서 상판 아래 → 바닥으로 벌어진 두 다리 + 바닥 막대
  const auto tube = srf_simulator::rounded_rect_section(0.02, 0.012, 0.008, 3);
  for (const double sx : {-1.0, 1.0}) {
    const double x = sx * (hx - 0.08);
    for (const double sy : {-1.0, 1.0}) {
      parts.push_back(mesh_part(srf_simulator::sweep({{x, sy * (hy - 0.22), kHeight - kTop}, {x, sy * (hy - 0.06), 0.015}}, tube, {1, 0, 0}, true), 0, 0, 0, frame).with(metal));
    }
    parts.push_back(mesh_part(srf_simulator::sweep({{x, -(hy - 0.24), kHeight - kTop - 0.015}, {x, hy - 0.24, kHeight - kTop - 0.015}}, tube, {0, 0, 1}, true), 0, 0, 0, frame).with(metal));
    parts.push_back(hidden(box(x, 0, 0.02, hy - 0.06, 0.0, kHeight - kTop, frame)));
  }
  // 흠집: 커피 자국 (얇은 고리) · 깨진 모서리 (모서리가 떨어져 나가 속이 보이는 자리)
  if (v.chance(0.5)) {
    const double x = v.uniform(-hx + 0.2, hx - 0.2), y = v.uniform(-hy + 0.15, hy - 0.15), r = v.uniform(0.03, 0.045);
    parts.push_back(mesh_part(srf_simulator::lathe({{r - 0.004, 0.0}, {r, 0.0}, {r, 0.0004}, {r - 0.004, 0.0004}}, 32), x, y, kHeight + 0.0002, {0.55, 0.42, 0.3}));
  }
  if (v.chance(0.35)) {
    const double sx = v.chance(0.5) ? 1.0 : -1.0, sy = v.chance(0.5) ? 1.0 : -1.0;
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(0.025, 0.02, kTop / 2.0 + 0.001, 0.004, 2), 0.004, seed + 77U), sx * (hx - 0.012), sy * (hy - 0.01),
                              kHeight - kTop / 2.0, {0.62, 0.55, 0.45})
                        .with({"chipboard", 0.2, 0.05}));
  }
  // 소품 (화면에만): 오른쪽 앞 · 왼쪽 뒤 자리에 seed 로 몇 개
  const double top = kHeight;
  for (int i = 0, n = 1 + v.pick(3); i < n; ++i) {
    const double x = v.uniform(-hx + 0.15, hx - 0.15), y = v.uniform(-hy + 0.12, -hy + 0.3), yaw = v.uniform(-0.5, 0.5);
    switch (v.pick(4)) {
      case 0:  // 종이 뭉치
        parts.push_back(mesh_part(srf_simulator::rounded_box(0.105, 0.148, 0.004 + v.uniform(0.0, 0.01), 0.002, 1), x, y, top + 0.008, {0.97, 0.97, 0.95}, yaw).with({"paper", 0.21, 0.05}));
        break;
      case 1:  // 머그컵
        parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.04, 0.0}, {0.042, 0.095}, {0.036, 0.095}, {0.034, 0.01}, {0.0, 0.01}}), x, y, top,
                                  v.shade(std::array<double, 3>{0.85, 0.3, 0.2}, 0.3)).with({"plastic_1", 0.1, 0.6}));
        break;
      case 2:  // 공책
        parts.push_back(mesh_part(srf_simulator::rounded_box(0.1, 0.14, 0.008, 0.004, 2), x, y, top + 0.008, v.shade(std::array<double, 3>{0.5, 0.6, 0.9}, 0.4), yaw).with({v.material("leather", {1, 2, 3}), 0.15, 0.2}));
        break;
      default:  // 작은 화분
        parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.045, 0.0}, {0.055, 0.09}, {0.0, 0.09}}), x, y, top, {0.92, 0.92, 0.9}).with({"plastic", 0.2, 0.4}));
        parts.push_back(sphere(x, y, 0.07, top + 0.15, {0.45, 0.85, 0.4}, false).with({"leaves", 0.25, 0.05}));
        break;
    }
  }
  return parts;
}

}  // namespace srf_simulator
