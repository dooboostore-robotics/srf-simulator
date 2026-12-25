#include "srf_simulator/objects/desk/desk.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <algorithm>
#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Desk::Desk(double width, double depth, std::array<double, 3> top_color, unsigned seed) : Solid(worn(make_parts(width, depth, top_color, seed), seed, Wear::furniture()), 35.0) {}

int Desk::drawer_side(unsigned seed) { return std::array<int, 3>{0, -1, 1}[seed % 9 / 3]; }

// seed 마다 고르는 구조: 다리 (A자 · 사각 기둥 · 패널 측판) · 서랍 보조대 (없음 · 왼쪽 · 오른쪽) · 상판 두께 · 모서리 반경 · 케이블 트레이
std::vector<SolidPart> Desk::make_parts(double width, double depth, std::array<double, 3> top_color, unsigned seed) {
  Variation v(seed);
  const double top_t = std::array<double, 3>{0.025, 0.03, 0.04}[static_cast<std::size_t>(v.pick(3))];
  const double corner = std::min(std::array<double, 3>{0.002, 0.008, 0.016}[static_cast<std::size_t>(v.pick(3))], 0.45 * top_t);
  // 다리 · 서랍 보조대 조합을 seed % 9 로 돌려 8 seed 가 모두 다른 실루엣이 되게 한다
  const int combo = static_cast<int>(seed % 9);
  const int base = combo % 3;      // 0 = A자 다리 · 1 = 사각 기둥 · 2 = 패널 측판
  const int pedestal = drawer_side(seed) == 0 ? 0 : drawer_side(seed) < 0 ? 1 : 2;  // 0 = 없음 · 1 = 왼쪽 (−x) 서랍 보조대 · 2 = 오른쪽 (+x)
  const bool tray = v.chance(0.5);
  const double kHeight = kTopHeight, top_base = kHeight - top_t;
  const double hx = width / 2.0, hy = depth / 2.0;
  const Color frame{0.92, 0.92, 0.93};
  const Surface plastic{v.material("plastic", {1, 4}), 0.6, 0.45}, metal{v.material("metal", {2, 3, 4}), 0.3, 0.6};
  using namespace fittings;
  Variation look(seed * 7919U + 11U);  // 소품의 겉모습만
  Pile glides, screws, dark;
  std::vector<SolidPart> parts{mesh_part(srf_simulator::rounded_box(hx, hy, top_t / 2.0, corner, 3), 0, 0, kHeight - top_t / 2.0, v.shade(top_color, 0.02)).with(plastic),
                               hidden(box(0, 0, hx, hy, top_base, top_t, top_color))};
  // 상판 테두리 띠 (엣지밴딩): 상판 옆면을 두른 조금 다른 색 ABS 띠
  const Color band = v.shade({top_color[0] * 0.9, top_color[1] * 0.9, top_color[2] * 0.9}, 0.02);
  for (const double sy : {-1.0, 1.0}) parts.push_back(box(0, sy * (hy + 0.0008), hx - 0.01, 0.0008, top_base + 0.002, top_t - 0.004, band, false).with({"plastic_4", 0.3, 0.5}));
  for (const double sx : {-1.0, 1.0}) parts.push_back(box(sx * (hx + 0.0008), 0, 0.0008, hy - 0.01, top_base + 0.002, top_t - 0.004, band, false).with({"plastic_4", 0.3, 0.5}));
  // 케이블 트레이: 상판 뒤쪽 밑에 매달린 얇은 통 (보이기만 한다)
  if (tray) {
    parts.push_back(hidden(box(0, hy - 0.07, hx * 0.5, 0.05, top_base - 0.06, 0.05, frame, false)));
    Pile wire;  // 철망 바구니
    for (int i = 0; i <= 14; ++i) {
      const double x = hx * (i / 14.0 - 0.5);
      wire.add(tube({{x, hy - 0.12, top_base - 0.002}, {x, hy - 0.115, top_base - 0.055}, {x, hy - 0.025, top_base - 0.055}, {x, hy - 0.02, top_base - 0.002}}, 0.0018, 5));
    }
    for (const double y : {-0.118, -0.09, -0.07, -0.05, -0.022}) wire.add(tube({{-hx * 0.5, hy + y, top_base - (y < -0.1 || y > -0.03 ? 0.03 : 0.057)}, {hx * 0.5, hy + y, top_base - (y < -0.1 || y > -0.03 ? 0.03 : 0.057)}}, 0.0022, 5));
    parts.push_back(wire.part({0.75, 0.76, 0.78}, metal));
  }
  // 서랍 보조대: 한쪽 끝에 서랍장 (앞면 −y), 그 쪽 다리는 빼고 서랍장이 받친다
  const double ped_x = pedestal == 0 ? 0.0 : (pedestal == 1 ? -1.0 : 1.0) * (hx - 0.27), ped_hy = std::min(0.27, hy - 0.03), ped_h = top_base - 0.08;
  if (pedestal != 0) {
    const Color drawer_color = v.shade({0.9, 0.9, 0.91}, 0.04);
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.19, ped_hy, ped_h / 2.0, 0.01, 2), ped_x, 0, 0.08 + ped_h / 2.0, frame).with(plastic));
    parts.push_back(hidden(box(ped_x, 0, 0.19, ped_hy, 0.08, ped_h, frame)));
    board(parts, box(ped_x, 0, 0.17, ped_hy - 0.02, 0.0, 0.08, {0.12, 0.12, 0.13}).with({"plastic_1", 0.3, 0.4}));  // 걸레받이: 바닥까지 닿아 책상 이쪽을 받친다 (없으면 책상이 기운다)
    const int drawers = 3;
    const double dh = ped_h / drawers;
    for (int i = 0; i < drawers; ++i) {
      const double z = 0.08 + i * dh;
      parts.push_back(mesh_part(rounded_box(0.185, 0.004, dh / 2.0 - 0.003, 0.003, 2), ped_x, -ped_hy - 0.004, z + dh / 2.0, drawer_color).with({"plastic", 0.5, 0.45}));
      parts.push_back(hidden(box(ped_x, -ped_hy - 0.004, 0.185, 0.004, z + 0.01, dh - 0.02, drawer_color, false)));
      parts.push_back(hidden(box(ped_x, -ped_hy - 0.012, 0.05, 0.006, z + dh * 0.7, 0.012, {0.55, 0.56, 0.58}, false)));
      const double hz = z + dh * 0.7 + 0.006, yf = -ped_hy - 0.008;
      parts.push_back(mesh_part(tube({{ped_x - 0.055, yf, hz}, {ped_x - 0.047, yf - 0.011, hz}, {ped_x + 0.047, yf - 0.011, hz}, {ped_x + 0.055, yf, hz}}, 0.004), 0, 0, 0, {0.55, 0.56, 0.58}).with({"brushed_metal", 0.1, 0.8}).metal());
      if (i == drawers - 1) dark.add(lathe({{0.007, 0.0}, {0.007, 0.002}, {0.0, 0.002}}, 14), ped_x + 0.15, yf, z + dh * 0.78, 0.0, 0.0, 1.5707963267948966);  // 열쇠 구멍
    }
  }
  // 다리: 한쪽이 서랍장이면 그 쪽은 빼고 다른 쪽만 세운다
  const auto tube = srf_simulator::rounded_rect_section(0.02, 0.012, 0.008, 3);
  for (const double sx : {-1.0, 1.0}) {
    if (pedestal != 0 && sx * (pedestal == 1 ? -1.0 : 1.0) > 0) continue;  // 서랍장 쪽
    const double x = sx * (hx - 0.08);
    if (base == 0) {  // A자 다리
      for (const double sy : {-1.0, 1.0}) parts.push_back(mesh_part(srf_simulator::sweep({{x, sy * (hy - 0.22), top_base}, {x, sy * (hy - 0.06), 0.015}}, tube, {1, 0, 0}, true), 0, 0, 0, frame).with(metal));
      parts.push_back(mesh_part(srf_simulator::sweep({{x, -(hy - 0.24), top_base - 0.015}, {x, hy - 0.24, top_base - 0.015}}, tube, {0, 0, 1}, true), 0, 0, 0, frame).with(metal));
      parts.push_back(hidden(box(x, 0, 0.02, hy - 0.06, 0.0, top_base, frame)));
      for (const double sy : {-1.0, 1.0}) {
        glides.add(foot(0.02, 0.022), x, sy * (hy - 0.06), 0.0);
        dark.add(rounded_box(0.045, 0.05, 0.003, 0.002, 1), x, sy * (hy - 0.23), top_base - 0.003);
        for (const double dx : {-0.032, 0.032}) screws.add(bolt(0.005), x + dx, sy * (hy - 0.23), top_base - 0.006, 0.0, 3.14159265358979);
      }
    } else if (base == 1) {  // 사각 기둥 네 개 (앞뒤 기둥 + 가로대)
      for (const double sy : {-1.0, 1.0}) board(parts, box(x, sy * (hy - 0.05), 0.018, 0.018, 0.0, top_base, frame).with(metal), 0.004), glides.add(rounded_box(0.02, 0.02, 0.004, 0.002, 1), x, sy * (hy - 0.05), 0.004);
      board(parts, box(x, 0, 0.012, hy - 0.05, 0.02, 0.02, frame, false).with(metal), 0.004);
      parts.push_back(mesh_part(rounded_box(0.015, hy - 0.05, 0.015, 0.004, 1), x, 0, top_base - 0.015, frame).with(metal));
    } else {  // 패널 측판: 옆을 막은 얇은 판 (충돌 있음)
      board(parts, box(sx * (hx - 0.05), 0, 0.0125, hy - 0.03, 0.0, top_base, look.shade(top_color, 0.02)).with(plastic), 0.002);
      for (const double sy : {-1.0, 1.0}) glides.add(foot(0.018, 0.02), sx * (hx - 0.05), sy * (hy - 0.08), 0.0);
      for (const double sy : {-0.6, 0.6}) screws.add(lathe({{0.009, 0.0}, {0.008, 0.001}, {0.0, 0.001}}, 16), sx * (hx - 0.05) - sx * 0.0125, sy * hy, top_base - 0.05, 0.0, -sx * 1.5707963267948966);
    }
  }
  if (base == 2 && pedestal == 0) parts.push_back(mesh_part(rounded_box(hx - 0.065, 0.009, 0.15, 0.002, 1), 0, hy - 0.12, top_base - 0.17, look.shade(top_color, 0.02)).with(plastic));  // 앞가림판
  dark.add(lathe({{0.022, 0.0}, {0.030, 0.0}, {0.030, 0.0015}, {0.027, 0.0025}, {0.0, 0.0025}}, 24), look.chance(0.5) ? hx - 0.12 : -hx + 0.12, hy - 0.07, kHeight);  // 전선 구멍 마개
  parts.push_back(dark.part({0.2, 0.2, 0.21}, {"plastic_1", 0.2, 0.4}));
  parts.push_back(glides.part({0.1, 0.1, 0.1}, {"rubber", 0.1, 0.15}));
  parts.push_back(screws.part({0.6, 0.61, 0.63}, {"brushed_metal", 0.1, 0.7}).metal());
  // 흠집: 커피 자국 (얇은 고리) · 깨진 모서리 (모서리가 떨어져 나가 속이 보이는 자리)
  if (v.chance(0.5)) {
    const double x = v.uniform(-hx + 0.2, hx - 0.2), y = v.uniform(-hy + 0.15, hy - 0.15), r = v.uniform(0.03, 0.045);
    parts.push_back(mesh_part(srf_simulator::lathe({{r - 0.004, 0.0}, {r, 0.0}, {r, 0.0004}, {r - 0.004, 0.0004}}, 32), x, y, kHeight + 0.0002, {0.55, 0.42, 0.3}).rough(roughness::kPaper));
  }
  if (v.chance(0.35)) {
    const double sx = v.chance(0.5) ? 1.0 : -1.0, sy = v.chance(0.5) ? 1.0 : -1.0;
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(0.025, 0.02, top_t / 2.0 + 0.001, 0.004, 2), 0.004, seed + 77U), sx * (hx - 0.03), sy * (hy - 0.03),
                              kHeight - top_t / 2.0, {0.62, 0.55, 0.45})
                        .with({"chipboard", 0.2, 0.05}));
  }
  // 소품 (화면에만): 오른쪽 앞 · 왼쪽 뒤 자리에 seed 로 몇 개
  const double top = kHeight;
  for (int i = 0, n = 1 + v.pick(3); i < n; ++i) {
    const double x = v.uniform(-hx + 0.15, hx - 0.15), y = v.uniform(-hy + 0.2, -hy + 0.28), yaw = v.uniform(-0.5, 0.5);  // 공책 (기울면 반깊이 0.17) 이 발자국 밖으로 안 나가게
    switch (v.pick(4)) {
      case 0: {  // 종이 뭉치: 조금씩 어긋난 장들
        const double thick = 0.004 + v.uniform(0.0, 0.01);
        Pile sheets;
        for (int k = 0; k < 4; ++k) sheets.add(grid_box(0.105, 0.148, thick / 4.0, 1.0), x + look.uniform(-0.004, 0.004), y + look.uniform(-0.004, 0.004), top + (2 * k + 1) * thick / 4.0, yaw + look.uniform(-0.05, 0.05));
        parts.push_back(sheets.part({0.97, 0.97, 0.95}, {"paper", 0.21, 0.05}));
        break;
      }
      case 1: {  // 머그컵: 손잡이 · 커피
        const Color glaze = v.shade(std::array<double, 3>{0.85, 0.3, 0.2}, 0.3);
        Pile cup;
        cup.add(lathe({{0.0, 0.0}, {0.036, 0.0}, {0.040, 0.005}, {0.042, 0.092}, {0.041, 0.095}, {0.039, 0.093}, {0.037, 0.012}, {0.0, 0.01}}, 28), x, y, top);
        cup.add(fittings::tube(bezier({0.038, 0, 0.078}, {0.075, 0, 0.082}, {0.072, 0, 0.022}, {0.037, 0, 0.024}, 10), 0.0055, 8), x, y, top, look.uniform(-1.2, 1.2));
        parts.push_back(cup.part(glaze, {"plastic_1", 0.1, 0.6}));
        parts.push_back(mesh_part(lathe({{0.038, 0.0}, {0.0, 0.0}}, 20), x, y, top + 0.075, {0.16, 0.08, 0.04}).rough(0.15));
        break;
      }
      case 2: {  // 공책: 표지 · 속지 · 고무줄 · 펜
        const Color cover = v.shade(std::array<double, 3>{0.5, 0.6, 0.9}, 0.4);
        const Surface hide{v.material("leather", {1, 2, 3}), 0.15, 0.2};
        Pile covers, band;
        for (const double z : {0.0015, 0.0145}) covers.add(rounded_box(0.1, 0.14, 0.0015, 0.001, 1), x, y, top + z, yaw);
        covers.add(rounded_box(0.003, 0.14, 0.008, 0.002, 1), x - 0.098 * std::cos(yaw), y - 0.098 * std::sin(yaw), top + 0.008, yaw);
        band.add(rounded_box(0.003, 0.1405, 0.0086, 0.0008, 1), x + 0.08 * std::cos(yaw), y + 0.08 * std::sin(yaw), top + 0.0086, yaw);
        band.add(fittings::tube({{0.0, -0.065, 0.0}, {0.0, 0.06, 0.0}}, 0.004, 8), x - 0.02 * std::cos(yaw), y - 0.02 * std::sin(yaw), top + 0.0202, yaw + look.uniform(-0.5, 0.5));
        parts.push_back(covers.part(cover, hide));
        parts.push_back(mesh_part(grid_box(0.096, 0.136, 0.005, 1.0), x, y, top + 0.008, {0.95, 0.93, 0.87}, yaw).with({"paper", 0.2, 0.05}));
        parts.push_back(band.part({0.12, 0.12, 0.14}, {"plastic_1", 0.1, 0.4}));
        break;
      }
      default: {  // 작은 화분: 잎이 하나씩 돋는다
        parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.042, 0.0}, {0.046, 0.006}, {0.054, 0.086}, {0.055, 0.09}, {0.050, 0.09}, {0.049, 0.08}, {0.0, 0.08}}, 28), x, y, top, {0.92, 0.92, 0.9}).with({"plastic", 0.2, 0.4}));
        parts.push_back(hidden(sphere(x, y, 0.07, top + 0.15, {0.45, 0.85, 0.4}, false)));
        parts.push_back(mesh_part(lathe({{0.049, 0.0}, {0.0, 0.003}}, 20), x, y, top + 0.081, {0.2, 0.14, 0.1}).with({"soil", 0.1, 0.0}));
        Pile leaves;
        for (int k = 0; k < 22; ++k) {
          const double turn = 2.399963 * k, lift = 1.35 - 0.05 * k, length = look.uniform(0.06, 0.085);
          leaves.add(leaf(length, 0.4 * length, 0.35 * length), x, y, top + 0.082 + 0.0018 * (22 - k), turn, -lift);
        }
        parts.push_back(leaves.part(v.shade({0.38, 0.62, 0.3}, 0.08), {"leaves", 0.25, 0.1}));
        break;
      }
    }
  }
  return parts;
}

}  // namespace srf_simulator
