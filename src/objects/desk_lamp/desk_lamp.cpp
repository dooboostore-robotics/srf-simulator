#include "srf_simulator/objects/desk_lamp/desk_lamp.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


DeskLamp::DeskLamp(double desk_height, unsigned seed) : Solid(worn(make_parts(desk_height, seed), seed, Wear::plastic()), 1.2) {}

std::vector<SolidPart> DeskLamp::make_parts(double desk_height, unsigned seed) {
  Variation v(seed);
  const double turn = v.uniform(-0.8, 0.8);
  const double c = std::cos(turn), s = std::sin(turn);
  const Color black = v.chance(0.75) ? v.shade({0.17, 0.17, 0.18}, 0.2)  // 진회색 분체 도장 (잔결 무광 — plastic_3 질감. 너무 검으면 질감이 안 보인다)
                                     : v.shade({0.9, 0.9, 0.88}, 0.04);  // 흰색 도장
  const double base_top = desk_height + 0.022;
  // 받침: 둥근 원판 또는 직사각 받침
  const bool round_base = v.chance(0.5);
  std::vector<SolidPart> parts;
  if (round_base) {
    parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.08, 0.0}, {0.078, 0.015}, {0.02, 0.022}, {0.0, 0.022}}), 0, 0, desk_height, black).with({"plastic_3", 0.15, 0.35}));
    parts.push_back(hidden(cyl(0, 0, 0.08, desk_height, 0.022, black)));  // 받침 (충돌)
  } else {
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.095, 0.07, 0.011, 0.008, 2), 0, 0, desk_height + 0.011, black).with({"plastic_3", 0.15, 0.35}));
    parts.push_back(hidden(box(0, 0, 0.095, 0.07, desk_height, 0.022, black)));  // 받침 (충돌)
  }
  parts.back().density = 40.0;  // 받침이 쇳덩이라 (갓은 속이 비었다) 팔을 뻗고도 안 넘어진다: 무게의 거의 모두가 받침에 있다
  // 팔: 관절 두 마디 (접이식) 또는 곡선 한 줄 (구즈넥 — 한 번 굽은 긴 목)
  const bool gooseneck = v.chance(0.4);
  double hx = 0.0, hz = 0.0;  // 갓이 달리는 자리 (팔 끝)
  if (gooseneck) {
    const double reach = v.uniform(0.2, 0.28), height = v.uniform(0.38, 0.5), bend = v.uniform(0.6, 1.0);
    const auto path = srf_simulator::bezier({0, 0, base_top}, {0.0, 0.0, base_top + height * 0.55}, {reach * bend, 0.0, base_top + height * 1.05}, {reach, 0.0, base_top + height * 0.85}, 24);
    hx = reach;
    hz = base_top + height * 0.85;
    parts.push_back(mesh_part(srf_simulator::sweep(path, srf_simulator::circle_section(0.007, 10), {0, 1, 0}), 0, 0, 0, black, turn).with({"plastic_3", 0.15, 0.45}));
    for (const std::size_t i : {0U, 8U, 16U}) parts.push_back(hidden_rod(path[i], path[i + 8], 0.007, black, turn));  // 목 (충돌)
  } else {
    const double lower = 0.30, upper = 0.28, tilt_low = v.uniform(0.1, 0.5), tilt_up = v.uniform(1.2, 1.9);  // 위 마디는 너무 아래로 접히지 않는다 (갓이 받침에 붙지 않게)
    const double jx = lower * std::sin(tilt_low), jz = base_top + lower * std::cos(tilt_low);
    hx = jx + upper * std::sin(tilt_up), hz = jz + upper * std::cos(tilt_up);
    const auto arm = srf_simulator::sweep({{0, 0, base_top}, {jx, 0, jz}}, srf_simulator::circle_section(0.009, 12), {1, 0, 0});
    const auto arm2 = srf_simulator::sweep({{jx, 0, jz}, {hx, 0, hz}}, srf_simulator::circle_section(0.009, 12), {1, 0, 0});
    parts.push_back(mesh_part(arm, 0, 0, 0, black, turn).with({"plastic_3", 0.15, 0.45}));
    parts.push_back(sphere(jx * c, jx * s, 0.016, jz, black, false).with({"plastic_3", 0.15, 0.45}));
    parts.push_back(mesh_part(arm2, 0, 0, 0, black, turn).with({"plastic_3", 0.15, 0.45}));
    const Vec3f foot{0, 0, static_cast<float>(base_top)}, elbow{static_cast<float>(jx), 0, static_cast<float>(jz)}, wrist{static_cast<float>(hx), 0, static_cast<float>(hz)};
    parts.push_back(hidden_rod(foot, elbow, 0.009, black, turn)), parts.push_back(hidden_rod(elbow, wrist, 0.009, black, turn));  // 팔 (충돌)
  }
  // 갓: 입구 (z = 0) 가 아래 · 앞 (+x, 팔이 뻗은 쪽) 을 보게 숙여 꼭지 (z = 0.09) 를 팔 끝에 단다.
  //   모양 세 가지: 원뿔 (고깔) · 반구 (돔) · 원통 (드럼)
  const int shape = v.pick(3);
  const double nod = v.uniform(0.35, 0.6), top = 0.09;
  std::vector<srf_simulator::Vec2f> profile;
  if (shape == 0) {
    profile = {{0.012, 0.09}, {0.02, 0.085}, {0.05, 0.02}, {0.058, 0.0}, {0.054, 0.0}, {0.046, 0.015}};
  } else if (shape == 1) {  // 돔: 바깥 호 (꼭지 → 가장자리) 와 안쪽 호 (돌아오기)
    constexpr int kSteps = 6;
    constexpr double kHalfPi = 1.5707963267948966;
    for (int i = 0; i <= kSteps; ++i) {
      const double a = kHalfPi * i / kSteps;
      profile.push_back({0.012 + 0.048 * std::sin(a), 0.02 + 0.07 * std::cos(a)});
    }
    for (int i = kSteps; i >= 0; --i) {
      const double a = kHalfPi * i / kSteps;
      profile.push_back({0.008 + 0.048 * std::sin(a), 0.016 + 0.068 * std::cos(a)});
    }
  } else {  // 드럼: 곧은 원통 (아래는 열려 있다)
    profile = {{0.05, 0.0}, {0.052, 0.0}, {0.052, 0.085}, {0.045, 0.095}, {0.038, 0.095}, {0.044, 0.085}, {0.046, 0.0}};
  }
  const auto shade = srf_simulator::lathe(profile, 28);
  const double sx = hx + top * std::sin(nod), sz = hz - top * std::cos(nod);  // 숙인 뒤 꼭지가 팔 끝에 오는 메시 원점
  SolidPart head = mesh_part(shade, sx * c, sx * s, sz, black, turn);
  head.pitch = -nod;
  parts.push_back(head.with({"plastic_3", 0.15, 0.35}));
  const double middle = hx + 0.045 * std::sin(nod), half = 0.045;  // 갓 (충돌): 속이 찬 원기둥
  SolidPart shade_body = hidden(cyl(middle * c, middle * s, 0.055, hz - half * std::cos(nod) - half, 2.0 * half, black));
  shade_body.yaw = turn, shade_body.pitch = -nod;
  parts.push_back(shade_body);
  return parts;
}

}  // namespace srf_simulator
