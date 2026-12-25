#include "srf_simulator/objects/monitor/monitor.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>
#include <vector>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Monitor::Monitor(double desk_height, unsigned seed) : Solid(worn(make_parts(desk_height, seed), seed, Wear::plastic()), 4.0) {}

std::vector<SolidPart> Monitor::make_parts(double desk_height, unsigned seed) {
  Variation v(seed);
  const double crooked = v.uniform(-0.18, 0.18), cr = std::cos(crooked), sr = std::sin(crooked);
  const Surface metal{"brushed_metal", 0.15, 0.75};
  const Color silver = v.shade({0.72, 0.73, 0.75}, 0.05);
  const Color frame = v.chance(0.6) ? Color{0.1, 0.1, 0.11} : Color{0.62, 0.63, 0.65};  // 무광 검정 · 은색 몸통
  const double depth = v.chance(0.5) ? 0.012 : 0.02;  // 몸통 두께 (얇은 평면 · 두꺼운 뒤)
  // 배치: 단일 16:9 · 단일 울트라와이드 (21:9) · 듀얼 (16:9 두 장)
  struct Panel {
    double oy, hw, hh;  // 가운데에서 본 자리 (y) · 반폭 · 반높이
  };
  const int layout = v.pick(4);
  std::vector<Panel> panels;
  if (layout == 2) {
    const double hw = v.jitter(0.31, 0.08);
    panels.push_back({0.0, hw, hw * 9.0 / 21.0});
  } else if (layout == 3) {
    const double hw = v.jitter(0.14, 0.08);
    panels.push_back({-(hw + 0.02), hw, hw * 0.5625});
    panels.push_back({hw + 0.02, hw, hw * 0.5625});
  } else {
    const double hw = v.jitter(0.27, 0.12);
    panels.push_back({0.0, hw, hw * 0.5625});  // hw = 반폭 → 전체 16:9
  }
  const bool tfoot = v.chance(0.5);  // 받침: 둥근 원판 · 납작한 T 자 받침
  const double bottom = desk_height + 0.12;  // 화면 아랫면 높이 (받침 위)
  const double top = bottom + 0.05;          // 목이 올라가 몸통에 닿는 자리
  const auto at = [&](double lx, double ly) { return std::array<double, 2>{lx * cr - ly * sr, lx * sr + ly * cr}; };
  std::vector<SolidPart> parts;
  // 받침과 목
  if (tfoot) {
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.09, 0.14, 0.006, 0.004, 2), 0, 0, desk_height + 0.006, silver).with(metal).metal());
    parts.push_back(mesh_part(srf_simulator::sweep({{-0.01, 0, desk_height + 0.012}, {-0.012, 0, top}}, srf_simulator::rounded_rect_section(0.02, 0.008, 0.004, 2), {0, 1, 0}),
                              0, 0, 0, silver)
                        .with(metal).metal());
  } else {
    parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.11, 0.0}, {0.105, 0.008}, {0.03, 0.014}, {0.0, 0.014}}), 0, 0, desk_height, silver).with(metal).metal());
    parts.push_back(mesh_part(srf_simulator::sweep(srf_simulator::bezier({-0.02, 0, desk_height + 0.012}, {-0.04, 0, desk_height + 0.06}, {-0.03, 0, top - 0.04}, {-0.01, 0, top}, 12),
                                                   srf_simulator::rounded_rect_section(0.03, 0.008, 0.006, 3), {1, 0, 0}),
                              0, 0, 0, silver)
                        .with(metal).metal());
  }
  if (panels.size() == 2) {  // 듀얼: 목 끝에서 두 장 뒤로 가로지르는 가로대 (두 장 사이 틈에서도 보인다)
    const double reach = panels[1].oy + panels[1].hw - 0.02;
    const auto bar = at(-depth - 0.012, 0.0);
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.012, reach, 0.012, 0.004, 2), bar[0], bar[1], top, frame, crooked).with({"plastic_2", 0.25, 0.35}));
  }
  for (const auto& p : panels) {
    const double cz = bottom + p.hh;  // 화면 가운데 높이
    const auto body_at = at(0.0, p.oy), screen_at = at(depth + 0.0015, p.oy), vent_at = at(-depth - 0.0005, p.oy);
    parts.push_back(mesh_part(srf_simulator::rounded_box(depth, p.hw, p.hh, 0.008, 3), body_at[0], body_at[1], cz, frame, crooked).with({"plastic_2", 0.25, 0.35}));
    parts.push_back(hidden(box(body_at[0], body_at[1], depth, p.hw, bottom, 2.0 * p.hh, frame, true, crooked)));  // 몸통 (충돌)
    // 화면: 켜져 있으면 바탕화면 (편집기 · 표 · 브라우저 창, make_generated.py) 이 빛나고, 꺼져 있으면 검은 유리 (광택)
    const bool on = v.chance(0.7);
    SolidPart screen = on ? mesh_part(image_quad(2.0 * (p.hw - 0.008), 2.0 * (p.hh - 0.008)), screen_at[0], screen_at[1], cz, {0.92, 0.92, 0.92}, crooked)
                                .with({"screen_" + std::to_string(1 + v.pick(3)) + ".png", 1.0, 0.6}).rough(roughness::kScreen)
                          : mesh_part(srf_simulator::rounded_box(0.0015, p.hw - 0.008, p.hh - 0.008, 0.001, 1), screen_at[0], screen_at[1], cz, {0.03, 0.035, 0.04}, crooked)
                                .with({"plastic_1", 0.3, 0.95}).rough(roughness::kGlass);
    if (on) screen.emission = 0.85;
    parts.push_back(screen);
    // 뒤판 통풍구 (가로 홈 몇 줄)
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.002, p.hw * 0.5, 0.012, 0.0015, 1), vent_at[0], vent_at[1], cz + p.hh * 0.6, {0.12, 0.12, 0.13}, crooked));
  }
  // 책상 위에 얹히는 받침 (충돌). 쇠라 몸통보다 여섯 배쯤 촘촘하다: 무게의 반쯤이 아래에 있어 안 넘어진다
  parts.push_back(hidden(tfoot ? box(0, 0, 0.09, 0.14, desk_height, 0.012, silver) : cyl(0, 0, 0.11, desk_height, 0.015, silver)));
  parts.back().density = 6.0;
  parts.push_back(hidden(box(-0.012, 0, 0.012, 0.025, desk_height + 0.012, 0.12, silver)));  // 목 (충돌)
  return parts;
}

}  // namespace srf_simulator
