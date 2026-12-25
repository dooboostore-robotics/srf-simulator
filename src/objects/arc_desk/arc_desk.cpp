#include "srf_simulator/objects/arc_desk/arc_desk.hpp"

#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/objects/desk/desk.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include <algorithm>

namespace srf_simulator {


ArcDesk::ArcDesk(double radius, double from_deg, double to_deg, double depth, unsigned seed) : Solid(worn(make_parts(radius, from_deg, to_deg, depth, seed), seed, Wear::furniture()), 120.0) {}

std::vector<double> ArcDesk::leg_angles(double radius, double from_deg, double to_deg, unsigned seed) {
  Variation v(seed);
  v.pick(3), v.chance(0.5);  // 상판 두께 · 모서리 (make_parts 와 같은 차례)
  const int legs_style = v.pick(4);
  const double spacing = std::array<double, 3>{1.0, 1.4, 2.0}[static_cast<std::size_t>(v.pick(3))];
  const double a0 = from_deg * 3.14159265358979323846 / 180.0, a1 = to_deg * 3.14159265358979323846 / 180.0;
  if (legs_style == 3) return {a0, 0.5 * (a0 + a1), a1};  // 가운데 판이 없으면 호의 무게중심이 양끝을 잇는 선 밖이라 앞으로 넘어간다
  const int gaps = std::max(2, static_cast<int>(radius * (a1 - a0) / spacing));
  std::vector<double> angles;
  for (int i = 0; i <= gaps; ++i) angles.push_back(a0 + 0.04 + (a1 - a0 - 0.08) * i / gaps);
  return angles;
}

// seed 마다 고르는 구조: 다리 (A자 · 곧은 기둥 · 곡면 측판 · 양끝 판) · 다리 간격 · 상판 모서리 둥글기 · 케이블 트레이
std::vector<SolidPart> ArcDesk::make_parts(double radius, double from_deg, double to_deg, double depth, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846, kHeight = Desk::kTopHeight;  // 직선 책상과 같은 높이
  Variation v(seed);
  const double kTop = std::array<double, 3>{0.025, 0.03, 0.04}[static_cast<std::size_t>(v.pick(3))];
  const double corner = std::min(v.chance(0.5) ? 0.008 : 0.03, 0.45 * kTop);
  const int legs_style = v.pick(4);  // 0 = A자 · 1 = 곧은 기둥 · 2 = 곡면 측판 · 3 = 막은 판 셋 (양끝 · 가운데, 다리 없음)
  v.pick(3);                         // 다리 간격 (leg_angles 가 고른다)
  const std::vector<double> legs = leg_angles(radius, from_deg, to_deg, seed);
  const bool tray = v.chance(0.5);  // 케이블 트레이: 상판 밑 가운데 (보이기만 한다)
  const double a0 = from_deg * kPi / 180.0, a1 = to_deg * kPi / 180.0;
  const Color white = v.shade({0.96, 0.96, 0.95}, 0.02), frame{0.92, 0.92, 0.93};
  std::vector<SolidPart> parts{mesh_part(srf_simulator::sweep(srf_simulator::arc({0, 0, kHeight - kTop / 2.0}, radius, a0, a1, 96),
                                                              srf_simulator::rounded_rect_section(depth / 2.0, kTop / 2.0, corner, 3), {0, 0, 1}),
                                         0, 0, 0, white)
                                   .with({v.material("plastic", {1, 4}), 0.6, 0.45})};
  if (tray) {
    const double mid = 0.5 * (a0 + a1);
    parts.push_back(mesh_part(srf_simulator::sweep(srf_simulator::arc({0, 0, kHeight - kTop - 0.065}, radius, mid - 0.3 / radius, mid + 0.3 / radius, 12), {{-0.05, -0.02}, {0.05, -0.02}, {0.05, 0.03}, {0.046, 0.03}, {0.046, -0.016}, {-0.046, -0.016}, {-0.046, 0.03}, {-0.05, 0.03}}, {0, 0, 1}), 0, 0, 0, frame).with({"plastic_1", 0.3, 0.5}));  // 호를 따라 굽은 홈통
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
  if (legs_style == 3) {  // 막은 판: 호의 양 끝과 가운데에서 반지름 방향으로 선 얇은 판 (보이기도 · 부딪히기도 한다)
    for (const double t : legs) parts.push_back(box(radius * std::cos(t), radius * std::sin(t), depth / 2.0 - 0.02, 0.012, 0.0, kHeight - kTop, frame, true, t).with({"chipboard", 0.6, 0.1}));
  }
  fittings::Pile grommets, irons, soles;
  for (std::size_t i = 0; i + 1 < legs.size(); ++i) {  // 전선 구멍: 다리 사이마다 하나, 상판 뒤쪽 (바깥)
    const double t = 0.5 * (legs[i] + legs[i + 1]), at = radius + depth / 2.0 - 0.09;
    grommets.add(srf_simulator::lathe({{0.032, 0.0}, {0.032, 0.002}, {0.027, 0.003}, {0.024, 0.0012}, {0.0, 0.0012}}, 22), at * std::cos(t), at * std::sin(t), kHeight);
  }
  for (const double t : legs) {
    const double c = std::cos(t), s = std::sin(t);
    const auto at = [&](double r, double z) { return Vec3f{r * c, r * s, z}; };
    if (legs_style < 2) {  // 상판 밑 받침쇠 · 아래 가로대
      irons.add(fittings::bar(at(radius - depth / 2.0 + 0.14, kHeight - kTop - 0.006), at(radius + depth / 2.0 - 0.14, kHeight - kTop - 0.006), 0.025, 0.006));
      const double low = depth / 2.0 - (legs_style == 1 ? 0.2 : 0.08);
      irons.add(fittings::bar(at(radius - low, 0.16), at(radius + low, 0.16), 0.01, 0.014));
    }
    if (legs_style == 2) continue;
    for (const double side : {-1.0, 1.0}) {
      const double r = radius + side * (depth / 2.0 - (legs_style == 1 ? 0.2 : 0.05));
      soles.add(srf_simulator::lathe({{0.02, 0.0}, {0.02, 0.007}, {0.012, 0.016}, {0.0, 0.016}}, 14), r * c, r * s, 0.0);
    }
  }
  parts.push_back(grommets.part({0.15, 0.15, 0.16}, {"plastic_4", 0.2, 0.3}));
  if (legs_style < 2) parts.push_back(irons.part(frame, {"plastic_1", 0.3, 0.5}));
  if (legs_style != 2) parts.push_back(soles.part({0.1, 0.1, 0.1}, {"rubber", 0.1, 0.1}));
  for (const double t : legs) {
    if (legs_style >= 2) break;
    const double c = std::cos(t), s = std::sin(t);
    for (const double side : {-1.0, 1.0}) {
      const double r_top = radius + side * (depth / 2.0 - 0.2), r_foot = legs_style == 1 ? r_top : radius + side * (depth / 2.0 - 0.05);
      parts.push_back(mesh_part(srf_simulator::sweep({{r_top * c, r_top * s, kHeight - kTop}, {r_foot * c, r_foot * s, 0.015}}, tube, {-s, c, 0}, true), 0, 0, 0, frame)
                          .with({v.material("metal", {2, 3}), 0.3, 0.6}));
    }
  }
  for (const double t : legs) {  // 충돌 (보이지 않는 받침 상자)
    if (legs_style == 3) break;
    const double c = std::cos(t), s = std::sin(t);
    parts.push_back(hidden(box(radius * c, radius * s, depth / 2.0 - 0.05, 0.02, 0.0, kHeight - kTop, frame, true, t)));
  }
  return parts;
}

}  // namespace srf_simulator
