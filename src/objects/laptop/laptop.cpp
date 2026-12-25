#include "srf_simulator/objects/laptop/laptop.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <array>
#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Laptop::Laptop(double desk_height, unsigned seed) : Solid(worn(make_parts(desk_height, seed), seed, Wear::plastic()), 1.5) {}

std::vector<SolidPart> Laptop::make_parts(double desk_height, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  const double k = v.jitter(1.0, 0.06);                                // 크기: 폭 · 깊이 ±6 % (13 · 14 · 16 인치 사이)
  const double half_d = 0.115 * k, half_w = 0.165 * k;                  // 몸체 반깊이 (x) · 반폭 (y)
  const double thick = std::array<double, 3>{0.007, 0.009, 0.011}[static_cast<std::size_t>(v.pick(3))];  // 몸체 반두께: 얇은 · 보통 · 두꺼운 노트북
  const double lid = v.uniform(0.15, 0.55), yaw = v.uniform(-0.35, 0.35);  // 덮개를 뒤로 젖힌 각 · 놓인 방향
  const double c = std::cos(yaw), s = std::sin(yaw);
  const bool silver = v.chance(0.5);  // 맨 알루미늄 (짙은 것은 칠 · 착색이라 비금속으로 둔다)
  const Color body = silver ? v.shade({0.8, 0.81, 0.83}, 0.06)    // 은색 알루미늄
                            : v.shade({0.3, 0.31, 0.33}, 0.08);  // 짙은 회색 · 검정 계열
  const Surface shell{.texture = "brushed_metal", .size = 0.3, .gloss = 0.7, .metallic = silver ? 1.0 : 0.0};
  const auto at = [&](double lx, double ly) { return std::array<double, 2>{lx * c - ly * s, lx * s + ly * c}; };
  const double hinge_x = -half_d, lift = 0.11;  // 덮개 가운데: 경첩에서 덮개 반 높이
  const double base_top = desk_height + 2.0 * thick;
  const double lid_z = base_top + 0.002 + lift * std::cos(lid);  // 덮개 가운데 높이
  const auto lid_at = at(hinge_x - lift * std::sin(lid), 0.0);
  SolidPart cover = mesh_part(srf_simulator::rounded_box(0.004, half_w, 0.11, 0.003, 2), lid_at[0], lid_at[1], lid_z, body, yaw);
  cover.pitch = -lid;
  // 덮개 뒷면의 스티커 (절반): 덮개 자리 (지역 x = −0.0046, 세로 z = 0.03) 를 덮개 기울기 · 방향대로 옮긴다
  std::vector<SolidPart> parts;
  if (v.chance(0.5)) {
    const double px = -0.0046, pz = 0.03, p = -lid;
    const double wx = px * std::cos(p) + pz * std::sin(p), wz = -px * std::sin(p) + pz * std::cos(p);
    const double sx = lid_at[0] + wx * c, sy = lid_at[1] + wx * s;  // 덮개 가운데 (lid_at) + 기울어진 자리
    const Color sticker_color = std::array<Color, 3>{Color{0.9, 0.25, 0.2}, Color{0.2, 0.6, 0.9}, Color{0.95, 0.8, 0.2}}[static_cast<std::size_t>(v.pick(3))];
    SolidPart sticker = box(sx, sy, 0.0006, 0.022, lid_z + wz - 0.009, 0.018, sticker_color, false, yaw);
    sticker.pitch = p;
    parts.push_back(sticker.with({"plastic", 0.2, 0.6}));
  }
  // 화면: 켜져 있으면 바탕화면 그림이 빛나고, 꺼져 있으면 검은 유리. 베젤 (테두리) 두께가 seed 마다 다르다
  const double bezel = v.uniform(0.005, 0.016);
  const double sz = lid_z + 0.0045 * std::sin(lid);
  const auto screen_at = at(hinge_x - lift * std::sin(lid) + 0.0045 * std::cos(lid), 0.0);
  const bool on = v.chance(0.7);
  SolidPart screen = on ? mesh_part(image_quad(2.0 * (half_w - bezel), 2.0 * (0.11 - bezel)), screen_at[0], screen_at[1], sz, {0.92, 0.92, 0.92}, yaw)
                              .with({"screen_" + std::to_string(1 + v.pick(3)) + ".png", 1.0, 0.6}).rough(roughness::kScreen)
                        : mesh_part(srf_simulator::rounded_box(0.0008, half_w - bezel, 0.11 - bezel, 0.0005, 1), screen_at[0], screen_at[1], sz, {0.03, 0.035, 0.04}, yaw)
                              .with({"plastic_1", 0.3, 0.95}).rough(roughness::kGlass);
  screen.pitch = -lid;
  if (on) screen.emission = 0.85;
  parts.push_back(screen);
  // 덮개 (몸체 색 · 스티커 뒤에 놓인다)
  parts.insert(parts.begin(), cover.with(shell));
  SolidPart lid_body = hidden(box(lid_at[0], lid_at[1], 0.004, half_w, lid_z - 0.11, 0.22, body, true, yaw));  // 덮개 (충돌)
  lid_body.pitch = -lid;
  parts.push_back(lid_body);
  using namespace fittings;
  Pile black, rubber, hinge;
  const auto put = [&](Pile& pile, const std::shared_ptr<const Mesh>& mesh, double lx, double ly, double z, double more = 0.0) { const auto q = at(lx, ly); pile.add(mesh, q[0], q[1], z, yaw + more); };
  // 자판: 위를 보는 그림 판 (그림 위쪽 = 경첩 쪽). 자판 색이 seed 마다 (검정 · 흰 · 은색 키)
  const auto keys_at = at(-0.035 * k, 0.0);
  SolidPart keyboard = mesh_part(image_quad(0.28 * k, 0.14 * k), keys_at[0], keys_at[1], base_top + 0.0008, v.shade({0.9, 0.9, 0.92}, 0.12), yaw).with({"keyboard.png", 1.0, 0.3});
  keyboard.pitch = -kPi / 2.0;
  parts.push_back(keyboard);
  // 터치패드: 손목 받침 가운데의 얇은 판 (알루미늄보다 살짝 어둡다). 없는 것도 있다
  if (v.chance(0.8)) {
    const auto pad_at = at(0.077 * k, 0.0);
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.03 * k, 0.055 * k, 0.0004, 0.0003, 1), pad_at[0], pad_at[1], base_top + 0.0004, v.shade({0.72, 0.73, 0.75}, 0.04), yaw)
                        .with({.texture = "brushed_metal", .size = 0.3, .gloss = 0.4, .metallic = shell.metallic}));
  }
  // 몸체: 두께 2·thick · 폭 · 깊이 (k 로 함께) — 덮개 (폭) · 경첩 (뒤 가장자리) 과 같은 치수
  parts.insert(parts.begin(), mesh_part(srf_simulator::rounded_box(half_d, half_w, thick, 0.006, 3), 0, 0, desk_height + thick, body, yaw).with(shell));
  hinge.add(tube({{0.0, -half_w * 0.72, 0.0}, {0.0, half_w * 0.72, 0.0}}, 0.0045, 12), at(hinge_x + 0.001, 0.0)[0], at(hinge_x + 0.001, 0.0)[1], base_top + 0.001, yaw);  // 경첩
  parts.push_back(hinge.part(body, shell));
  for (const double sx : {-1.0, 1.0}) for (const double sy : {-1.0, 1.0}) put(rubber, lathe({{0.0, 0.0}, {0.007, 0.0}, {0.006, 0.0016}, {0.0, 0.0016}}, 12), sx * (half_d - 0.02), sy * (half_w - 0.025), desk_height - 0.0002);
  parts.push_back(rubber.part({0.07, 0.07, 0.07}, {"rubber", 0.1, 0.1}));
  for (const double side : {-1.0, 1.0}) {  // 옆의 꽂는 자리 · 자판 옆의 스피커 구멍
    for (int i = 0; i < 2; ++i) put(black, rounded_box(0.0045, 0.0006, 0.0014, 0.0005, 1), -half_d + 0.022 + 0.015 * i, side * (half_w + 0.0001), desk_height + thick);
    for (int i = 0; i < 12; ++i) put(black, rounded_box(0.0018, 0.0009, 0.0003, 0.0002, 1), (-0.085 + 0.009 * i) * k, side * (half_w - 0.011), base_top + 0.0002);
  }
  put(black, lathe({{0.0011, 0.0}, {0.0, 0.0003}}, 8), half_d - 0.004, half_w - 0.03, base_top);
  parts.push_back(black.part({0.05, 0.05, 0.06}).rough(0.6));
  {  // 화면 위의 카메라
    const double up = 0.11 - 0.5 * bezel, p = -lid;
    const auto eye = at(hinge_x - lift * std::sin(lid) + 0.0046 * std::cos(p) + up * std::sin(p), 0.0);
    SolidPart camera = mesh_part(rounded_box(0.0004, 0.0016, 0.0016, 0.0003, 2), eye[0], eye[1], lid_z - 0.0046 * std::sin(p) + up * std::cos(p), {0.02, 0.02, 0.03}, yaw);
    camera.pitch = p;
    parts.push_back(camera.rough(0.1));
  }
  // 옆면 통풍구 (몇 줄 · 없는 것도 있다)
  for (int i = 0, n = v.pick(4); i < n; ++i) {
    const double vx = (-0.07 + 0.018 * i) * k;
    const double sign = v.chance(0.5) ? 1.0 : -1.0;
    const auto vent_at = at(vx, sign * half_w);
    parts.push_back(box(vent_at[0], vent_at[1], 0.007, 0.0015, desk_height + thick - 0.002, 0.004, {0.08, 0.08, 0.09}, false, yaw));
  }
  parts.push_back(hidden(box(0, 0, half_d, half_w, desk_height, 2.0 * thick, body, true, yaw)));  // 책상 위에 얹히는 몸체 (충돌)
  return parts;
}

}  // namespace srf_simulator
