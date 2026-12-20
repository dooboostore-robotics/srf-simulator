#include "srf_simulator/objects/desk_lamp/desk_lamp.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


DeskLamp::DeskLamp(double desk_height, unsigned seed) : Solid(worn(make_parts(desk_height, seed), seed, Wear::plastic()), 1.2) {}

std::vector<SolidPart> DeskLamp::make_parts(double desk_height, unsigned seed) {
  Variation v(seed);
  const double lower = 0.30, upper = 0.28, tilt_low = v.uniform(0.1, 0.5), tilt_up = v.uniform(1.6, 2.2), turn = v.uniform(-0.8, 0.8);
  const double c = std::cos(turn), s = std::sin(turn);
  const Color black = v.shade({0.17, 0.17, 0.18}, 0.2);  // 진회색 분체 도장 (잔결 무광 — plastic_3 질감. 너무 검으면 질감이 안 보인다)
  const double base_top = desk_height + 0.02;
  const double jx = lower * std::sin(tilt_low), jz = base_top + lower * std::cos(tilt_low);
  const double hx = jx + upper * std::sin(tilt_up), hz = jz + upper * std::cos(tilt_up);
  const auto arm = srf_simulator::sweep({{0, 0, base_top}, {jx, 0, jz}}, srf_simulator::circle_section(0.009, 12), {1, 0, 0});
  const auto arm2 = srf_simulator::sweep({{jx, 0, jz}, {hx, 0, hz}}, srf_simulator::circle_section(0.009, 12), {1, 0, 0});
  const auto shade = srf_simulator::lathe({{0.012, 0.09}, {0.02, 0.085}, {0.05, 0.02}, {0.058, 0.0}, {0.054, 0.0}, {0.046, 0.015}}, 28);
  // 갓: 입구 (z = 0) 가 아래 · 앞 (+x, 팔이 뻗은 쪽) 을 보게 앞으로 0.5 rad 숙이고, 꼭지 (z = 0.09) 를 팔 끝 (hx, hz) 에 단다
  const double nod = 0.5, top = 0.09;
  const double sx = hx + top * std::sin(nod), sz = hz - top * std::cos(nod);  // 숙인 뒤 꼭지가 팔 끝에 오는 메시 원점
  SolidPart head = mesh_part(shade, sx * c, sx * s, sz, black, turn);
  head.pitch = -nod;
  return {mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.08, 0.0}, {0.078, 0.015}, {0.02, 0.022}, {0.0, 0.022}}), 0, 0, desk_height, black).with({"plastic_3", 0.15, 0.35}),
          mesh_part(arm, 0, 0, 0, black, turn).with({"plastic_3", 0.15, 0.45}), sphere(jx * c, jx * s, 0.016, jz, black, false).with({"plastic_3", 0.15, 0.45}),
          mesh_part(arm2, 0, 0, 0, black, turn).with({"plastic_3", 0.15, 0.45}), head.with({"plastic_3", 0.15, 0.35}),
          hidden(cyl(0, 0, 0.08, desk_height, 0.022, black))};  // 받침 (충돌)
}

}  // namespace srf_simulator
