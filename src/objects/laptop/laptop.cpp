#include "srf_simulator/objects/laptop/laptop.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Laptop::Laptop(double desk_height, unsigned seed) : Solid(worn(make_parts(desk_height, seed), seed, Wear::plastic()), 1.5) {}

std::vector<SolidPart> Laptop::make_parts(double desk_height, unsigned seed) {
  Variation v(seed);
  const double lid = v.uniform(0.15, 0.55), yaw = v.uniform(-0.35, 0.35);  // 덮개를 뒤로 젖힌 각 · 놓인 방향
  const double c = std::cos(yaw), s = std::sin(yaw);
  const Color alu = v.shade({0.8, 0.81, 0.83}, 0.06);
  const auto at = [&](double lx, double ly) { return std::array<double, 2>{lx * c - ly * s, lx * s + ly * c}; };
  const double hinge_x = -0.115, lift = 0.11;  // 덮개 가운데: 경첩에서 덮개 반 높이
  const auto lid_at = at(hinge_x - lift * std::sin(lid), 0.0);
  SolidPart cover = mesh_part(srf_simulator::rounded_box(0.004, 0.165, 0.11, 0.003, 2), lid_at[0], lid_at[1], desk_height + 0.018 + lift * std::cos(lid), alu, yaw);
  cover.pitch = -lid;
  const auto screen_at = at(hinge_x - lift * std::sin(lid) + 0.0045 * std::cos(lid), 0.0);
  // 화면: 켜져 있으면 바탕화면 그림이 빛나고, 꺼져 있으면 검은 유리
  const bool on = v.chance(0.7);
  const double sz = desk_height + 0.018 + lift * std::cos(lid) + 0.0045 * std::sin(lid);
  SolidPart screen = on ? mesh_part(image_quad(0.31, 0.19), screen_at[0], screen_at[1], sz, {0.92, 0.92, 0.92}, yaw).with({"screen_" + std::to_string(1 + v.pick(3)) + ".png", 1.0, 0.6})
                        : mesh_part(srf_simulator::rounded_box(0.0008, 0.155, 0.1, 0.0005, 1), screen_at[0], screen_at[1], sz, {0.03, 0.035, 0.04}, yaw).with({"plastic_1", 0.3, 0.95});
  screen.pitch = -lid;
  if (on) screen.emission = 0.85;
  // 자판: 위를 보는 그림 판 (그림 위쪽 = 경첩 쪽). 몸체 깊이 0.23 m (x -0.115 ~ 0.115) 중 뒤쪽에 두고, 앞쪽은 손목 받침 + 터치패드
  const auto keys_at = at(-0.035, 0.0);
  SolidPart keyboard = mesh_part(image_quad(0.28, 0.14), keys_at[0], keys_at[1], desk_height + 0.0168, {1.0, 1.0, 1.0}, yaw).with({"keyboard.png", 1.0, 0.3});
  keyboard.pitch = -1.5707963267948966;
  // 터치패드: 손목 받침 가운데의 얇은 판 (알루미늄보다 살짝 어둡다)
  const auto pad_at = at(0.077, 0.0);
  SolidPart trackpad = mesh_part(srf_simulator::rounded_box(0.03, 0.055, 0.0004, 0.0003, 1), pad_at[0], pad_at[1], desk_height + 0.0164, v.shade({0.72, 0.73, 0.75}, 0.04), yaw).with({"brushed_metal", 0.3, 0.4});
  // 몸체: 폭 0.33 (y) × 깊이 0.23 (x) × 두께 0.016 — 덮개 (폭 0.33) · 경첩 (뒤 가장자리 x = -0.115) 과 같은 치수
  return {mesh_part(srf_simulator::rounded_box(0.115, 0.165, 0.008, 0.006, 3), 0, 0, desk_height + 0.008, alu, yaw).with({"brushed_metal", 0.3, 0.7}),
          keyboard, trackpad, cover.with({"brushed_metal", 0.3, 0.7}), screen, hidden(box(0, 0, 0.115, 0.165, desk_height, 0.016, alu, true, yaw))};  // 책상 위에 얹히는 몸체 (충돌)
}

}  // namespace srf_simulator
