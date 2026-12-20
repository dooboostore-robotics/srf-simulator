#include "srf_simulator/objects/monitor/monitor.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Monitor::Monitor(double desk_height, unsigned seed) : Solid(worn(make_parts(desk_height, seed), seed, Wear::plastic()), 4.0) {}

std::vector<SolidPart> Monitor::make_parts(double desk_height, unsigned seed) {
  Variation v(seed);
  const double crooked = v.uniform(-0.18, 0.18), wide = v.jitter(0.27, 0.12), tall = wide * 1.125;  // wide = 반폭 → 전체 16:9
  const Surface metal{"brushed_metal", 0.15, 0.75};
  const Color silver = v.shade({0.72, 0.73, 0.75}, 0.05);
  const double cx = 0.0135 * std::cos(crooked), cy = 0.0135 * std::sin(crooked), cz = desk_height + 0.12 + tall / 2.0;
  // 화면: 켜져 있으면 바탕화면 (편집기 · 표 · 브라우저 창, make_generated.py) 이 빛나고, 꺼져 있으면 검은 유리 (광택)
  const bool on = v.chance(0.7);
  SolidPart screen = on ? mesh_part(image_quad(2.0 * (wide - 0.008), tall - 0.016), cx, cy, cz, {0.92, 0.92, 0.92}, crooked)
                              .with({"screen_" + std::to_string(1 + v.pick(3)) + ".png", 1.0, 0.6})
                        : mesh_part(srf_simulator::rounded_box(0.0015, wide - 0.008, tall / 2.0 - 0.008, 0.001, 1), cx, cy, cz, {0.03, 0.035, 0.04}, crooked)
                              .with({"plastic_1", 0.3, 0.95});
  if (on) screen.emission = 0.85;
  return {mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.11, 0.0}, {0.105, 0.008}, {0.03, 0.014}, {0.0, 0.014}}), 0, 0, desk_height, silver).with(metal),
          mesh_part(srf_simulator::sweep(srf_simulator::bezier({-0.02, 0, desk_height + 0.012}, {-0.04, 0, desk_height + 0.08}, {-0.03, 0, desk_height + 0.15}, {-0.01, 0, desk_height + 0.2}, 12),
                                         srf_simulator::rounded_rect_section(0.03, 0.008, 0.006, 3), {1, 0, 0}),
                    0, 0, 0, silver)
              .with(metal),
          mesh_part(srf_simulator::rounded_box(0.012, wide, tall / 2.0, 0.008, 3), 0, 0, desk_height + 0.12 + tall / 2.0, v.chance(0.6) ? Color{0.1, 0.1, 0.11} : Color{0.62, 0.63, 0.65}, crooked).with({"plastic_2", 0.25, 0.35}),  // 무광 검정 · 은색 몸통
          screen,
          // 뒤판 통풍구 (가로 홈 몇 줄)
          mesh_part(srf_simulator::rounded_box(0.002, wide * 0.5, 0.012, 0.0015, 1), -0.0125 * std::cos(crooked), -0.0125 * std::sin(crooked), cz + tall * 0.3,
                    {0.12, 0.12, 0.13}, crooked),
          hidden(cyl(0, 0, 0.11, desk_height, 0.015, silver))};  // 책상 위에 얹히는 받침 (충돌)
}

}  // namespace srf_simulator
