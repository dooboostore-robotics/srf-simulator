#include "srf_simulator/objects/arc_desk/arc_desk.hpp"

#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/objects/desk/desk.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include <algorithm>

namespace srf_simulator {


ArcDesk::ArcDesk(double radius, double from_deg, double to_deg, double depth, unsigned seed) : Solid(worn(make_parts(radius, from_deg, to_deg, depth, seed), seed, Wear::furniture()), 120.0) {}

// seed 마다 고르는 구조: 다리 (A자 · 곧은 기둥 · 곡면 측판 · 양끝 판) · 다리 간격 · 상판 모서리 둥글기 · 케이블 트레이
std::vector<SolidPart> ArcDesk::make_parts(double radius, double from_deg, double to_deg, double depth, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846, kHeight = Desk::kTopHeight;  // 직선 책상과 같은 높이
  Variation v(seed);
  const double kTop = std::array<double, 3>{0.025, 0.03, 0.04}[static_cast<std::size_t>(v.pick(3))];
  const double corner = std::min(v.chance(0.5) ? 0.008 : 0.03, 0.45 * kTop);
  const int legs_style = v.pick(4);  // 0 = A자 · 1 = 곧은 기둥 · 2 = 곡면 측판 · 3 = 양끝 막은 판 (다리 없음)
  const double spacing = std::array<double, 3>{1.0, 1.4, 2.0}[static_cast<std::size_t>(v.pick(3))];
  const bool tray = v.chance(0.5);  // 케이블 트레이: 상판 밑 가운데 (보이기만 한다)
  const double a0 = from_deg * kPi / 180.0, a1 = to_deg * kPi / 180.0;
  const Color white = v.shade({0.96, 0.96, 0.95}, 0.02), frame{0.92, 0.92, 0.93};
  std::vector<SolidPart> parts{mesh_part(srf_simulator::sweep(srf_simulator::arc({0, 0, kHeight - kTop / 2.0}, radius, a0, a1, 96),
                                                              srf_simulator::rounded_rect_section(depth / 2.0, kTop / 2.0, corner, 3), {0, 0, 1}),
                                         0, 0, 0, white)
                                   .with({v.material("plastic", {1, 4}), 0.6, 0.45})};
  if (tray) {
    const double mid = 0.5 * (a0 + a1);
    parts.push_back(box(radius * std::cos(mid), radius * std::sin(mid), 0.25, 0.05, kHeight - kTop - 0.07, 0.05, frame, false, mid + 1.5707963267948966).with({"plastic_1", 0.3, 0.5}));
  }
  // 충돌: 상판을 짧은 상자 조각들로 (보이지 않게)
  const int segments = std::max(2, static_cast<int>((to_deg - from_deg) / 8.0));
  const double step = (a1 - a0) / segments, chord = 2.0 * radius * std::sin(step / 2.0);
  for (int i = 0; i < segments; ++i) {
    const double t = a0 + (i + 0.5) * step;
    parts.push_back(hidden(box(radius * std::cos(t), radius * std::sin(t), depth / 2.0, chord / 2.0 + 0.02, kHeight - kTop, kTop, white, true, t)));
  }
  if (legs_style == 2) {  // 곡면 측판: 호를 따라 선 판 (가운데 반지름 · 높이 0.015 ~ 상판 아래)
    parts.push_back(mesh_part(srf_simulator::sweep(srf_simulator::arc({0, 0, 0.015}, radius, a0 + 0.02, a1 - 0.02, 96),
                                                   srf_simulator::rounded_rect_section(0.012, (kHeight - kTop - 0.015) / 2.0, 0.004, 2), {0, 0, 1}),
                              0, 0, (kHeight - kTop - 0.015) / 2.0 + 0.015, frame)
                        .with({"chipboard", 0.6, 0.1}));
  }
  // 다리 (A자 · 곧은 기둥): 호를 따라 spacing 마다, 반지름 방향으로 벌어진 두 다리 (곧은 기둥은 벌어지지 않는다)
  const auto tube = srf_simulator::rounded_rect_section(0.02, 0.012, 0.008, 3);
  const int legs = std::max(2, static_cast<int>(radius * (a1 - a0) / spacing)) + 1;
  if (legs_style == 3) {  // 양끝 판: 호의 양 끝을 반지름 방향으로 막는 얇은 판 (보이기도 · 부딪히기도 한다)
    for (const double t : {a0, a1}) parts.push_back(box(radius * std::cos(t), radius * std::sin(t), depth / 2.0 - 0.02, 0.012, 0.0, kHeight - kTop, frame, true, t).with({"chipboard", 0.6, 0.1}));
  }
  for (int i = 0; i < legs && legs_style < 2; ++i) {
    const double t = a0 + 0.04 + (a1 - a0 - 0.08) * i / (legs - 1), c = std::cos(t), s = std::sin(t);
    for (const double side : {-1.0, 1.0}) {
      const double r_top = radius + side * (depth / 2.0 - 0.2), r_foot = legs_style == 1 ? r_top : radius + side * (depth / 2.0 - 0.05);
      parts.push_back(mesh_part(srf_simulator::sweep({{r_top * c, r_top * s, kHeight - kTop}, {r_foot * c, r_foot * s, 0.015}}, tube, {-s, c, 0}, true), 0, 0, 0, frame)
                          .with({v.material("metal", {2, 3}), 0.3, 0.6}));
    }
  }
  for (int i = 0; i < legs && legs_style != 3; ++i) {  // 충돌 (보이지 않는 받침 상자)
    const double t = a0 + 0.04 + (a1 - a0 - 0.08) * i / (legs - 1), c = std::cos(t), s = std::sin(t);
    parts.push_back(hidden(box(radius * c, radius * s, depth / 2.0 - 0.05, 0.02, 0.0, kHeight - kTop, frame, true, t)));
  }
  return parts;
}

}  // namespace srf_simulator
