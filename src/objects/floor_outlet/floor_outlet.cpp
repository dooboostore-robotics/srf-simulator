#include "srf_simulator/objects/floor_outlet/floor_outlet.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

FloorOutlet::FloorOutlet(double target_x, double target_y, double desk_height, unsigned seed) : Solid(worn(make_parts(target_x, target_y, desk_height, seed), seed, Wear::metal()), 0.0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> FloorOutlet::make_parts(double target_x, double target_y, double desk_height, unsigned seed) {
  constexpr double kFloor = 0.003;
  Variation v(seed);
  const Color steel = v.shade({0.75, 0.76, 0.78}, 0.06);
  // 판: 네모 · 둥근 (바닥에 붙은 원판). 위에 콘센트 구멍 (슬롯 한 쌍 · 한 개) 을 낸다
  const bool round_plate = v.chance(0.4);
  std::vector<SolidPart> parts;
  if (round_plate) {
    parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.055, 0.0}, {0.056, 0.003}, {0.05, 0.004}, {0.0, 0.004}}, 32), 0, 0, kFloor, steel)
                        .with({v.material("metal", {3, 4}), 0.2, 0.6}).metal());
  } else {
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.1, 0.1, 0.003, 0.004, 2), 0, 0, kFloor + 0.001, steel).with({v.material("metal", {3, 4}), 0.2, 0.6}).metal());
  }
  const Color slot{0.08, 0.08, 0.09};
  const int sockets = 1 + v.pick(2);  // 콘센트 구멍: 한 구멍 (접지 구멍만) 또는 두 구멍
  for (int i = 0; i < sockets; ++i) {
    const double ox = sockets == 1 ? 0.0 : (i == 0 ? -0.018 : 0.018);
    parts.push_back(box(ox, 0.0, 0.001, 0.007, kFloor + 0.0035, 0.0006, slot, false));
    parts.push_back(box(ox, 0.0, 0.0015, 0.0015, kFloor + 0.0035, 0.0006, slot, false));
  }
  const bool open = v.chance(0.4);
  if (open) {  // 뚜껑이 열려 비스듬히 서 있고 안의 콘센트 · 꽂힌 플러그가 보인다
    SolidPart lid = mesh_part(srf_simulator::rounded_box(0.002, 0.09, 0.07, 0.002, 1), -0.085, 0, kFloor + 0.06, steel);
    lid.pitch = -0.4;
    parts.push_back(lid.with({v.material("metal", {3, 4}), 0.2, 0.6}).metal());
    SolidPart lid_body = hidden(box(-0.085, 0, 0.002, 0.09, kFloor - 0.01, 0.14, steel));  // 선 뚜껑 (충돌). 전선은 7 mm 라 바퀴가 넘는다: 부딪히지 않는다
    lid_body.pitch = -0.4;
    parts.push_back(lid_body);
    parts.push_back(box(0, 0, 0.07, 0.07, kFloor - 0.001, 0.0025, {0.12, 0.12, 0.13}, false));
  }
  // 전선: 콘센트에서 바닥을 따라 구불구불 → 책상 다리 밑 → 다리를 타고 위로
  const Color colors[] = {{0.05, 0.05, 0.06}, {0.92, 0.92, 0.9}, {0.4, 0.4, 0.42}};
  for (int c = 0, n = 2 + v.pick(2); c < n; ++c) {
    std::vector<srf_simulator::Vec3f> path;
    const double side = (c - 1) * 0.015;
    path.push_back({0.02 * c - 0.02, side, kFloor + (open ? 0.03 : 0.006)});
    const int steps = 40;
    const double phase = v.uniform(0.0, 6.28), waves = v.uniform(2.0, 4.0), amplitude = v.uniform(0.03, 0.07);
    for (int i = 1; i <= steps; ++i) {
      const double t = static_cast<double>(i) / steps;
      // 바닥에 늘어진 전선: 부드러운 큰 굽이 몇 개 (끝으로 갈수록 곧게 다리로 간다)
      const double wiggle = std::sin(t * waves * 3.14159 + phase + c * 0.7) * amplitude * std::sin(t * 3.14159);
      const double nx = -target_y, ny = target_x, len = std::max(1e-6, std::hypot(nx, ny));
      path.push_back({target_x * t + nx / len * wiggle, target_y * t + ny / len * wiggle + side, kFloor + 0.004});
    }
    path.push_back({target_x + 0.008, target_y + side, kFloor + 0.02});
    path.push_back({target_x + 0.01, target_y + side, kFloor + 0.06});
    path.push_back({target_x + 0.012, target_y + side, desk_height - 0.03});
    parts.push_back(mesh_part(srf_simulator::sweep(path, srf_simulator::circle_section(0.0035, 8), {0, 0, 1}), 0, 0, 0, colors[c % 3]).with({"rubber", 0.05, 0.3}));
    if (open && c == 0) parts.push_back(mesh_part(srf_simulator::rounded_box(0.012, 0.018, 0.015, 0.004, 2), path[0][0], path[0][1], kFloor + 0.015, colors[c % 3]));
  }
  return parts;
}

}  // namespace srf_simulator
