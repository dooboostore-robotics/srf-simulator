#include "srf_simulator/objects/baler/baler.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

Baler::Baler(double side, double height, unsigned seed) : Solid(make_parts(side, height, seed), 0.0) {}

std::vector<SolidPart> Baler::make_parts(double side, double height, unsigned seed) {
  Variation v(seed);
  const Color paint = v.shade(std::array<Color, 4>{{{0.07, 0.17, 0.38}, {0.08, 0.26, 0.16}, {0.3, 0.32, 0.34}, {0.45, 0.09, 0.05}}}[static_cast<std::size_t>(v.pick(4))], 0.07), yellow = v.shade({0.72, 0.5, 0.04}, 0.05), dark{0.08, 0.08, 0.09}, bare{0.6, 0.61, 0.63};
  const double h = side / 2.0, top = height - 0.8, front = -h;
  const Surface coat{"metal_2", 1.0, 0.4, 1.0, 0.3};
  std::vector<SolidPart> parts;
  Pile body, ribs, steel, black, power;
  body.add(rounded_box(h, h, (top - 0.06) / 2.0, 0.02, 1), 0, 0, (top + 0.06) / 2.0);
  for (const double s : {-1.0, 1.0}) {  // 옆면의 보강대
    for (int i = 0; i < 5; ++i) ribs.add(bar({-h + 0.15 + i * (side - 0.3) / 4.0, s * (h + 0.03), 0.3}, {-h + 0.15 + i * (side - 0.3) / 4.0, s * (h + 0.03), top - 0.1}, 0.04, 0.03, 0.004));
    for (const double z : {0.34, top - 0.14}) ribs.add(bar({-h + 0.05, s * (h + 0.035), z}, {h - 0.05, s * (h + 0.035), z}, 0.035, 0.05, 0.004));
  }
  // 앞: 문 두 짝 (아래 쇠문, 위 창살문) · 경첩 · 돌림 걸쇠
  ribs.add(rounded_box(0.035, h - 0.2, 0.5, 0.01, 1), front - 0.035, 0, 0.85);
  for (const double z : {0.45, 0.85, 1.25}) ribs.add(bar({front - 0.09, -h + 0.25, z}, {front - 0.09, h - 0.25, z}, 0.025, 0.035, 0.004));
  ribs.add(bar({front - 0.04, -h + 0.25, 1.42}, {front - 0.04, h - 0.25, 1.42}, 0.03, 0.03, 0.004)).add(bar({front - 0.04, -h + 0.25, top - 0.12}, {front - 0.04, h - 0.25, top - 0.12}, 0.03, 0.03, 0.004));
  for (int i = 0; i <= 16; ++i) steel.add(tube({{front - 0.04, (h - 0.27) * (i / 8.0 - 1.0), 1.42}, {front - 0.04, (h - 0.27) * (i / 8.0 - 1.0), top - 0.12}}, 0.007, 8));
  black.add(rounded_box(0.004, h - 0.25, (top - 1.54) / 2.0, 0.002, 1), front - 0.004, 0, (top + 1.3) / 2.0);  // 투입구 안쪽의 어둠
  for (const double z : {0.5, 0.85, 1.2, 1.5, top - 0.2}) steel.add(tube({{front - 0.06, h - 0.17, z - 0.06}, {front - 0.06, h - 0.17, z + 0.06}}, 0.022, 12));
  steel.add(ring(0.17, 0.012, 24), front - 0.2, -h + 0.42, 0.85, 0, kPi / 2.0).add(tube({{front - 0.1, -h + 0.42, 0.85}, {front - 0.2, -h + 0.42, 0.85}}, 0.02, 10));
  for (int k = 0; k < 3; ++k) steel.add(tube({{front - 0.2, -h + 0.42, 0.85}, {front - 0.2, -h + 0.42 + 0.17 * std::cos(k * 2.094), 0.85 + 0.17 * std::sin(k * 2.094)}}, 0.008, 6));
  // 위: 실린더 받침 · 실린더 · 펌프 · 탱크 · 호스
  power.add(rounded_box(0.8, 0.8, 0.2, 0.02, 1), 0, 0, top + 0.2);
  for (const double x : {-0.4, 0.4}) {
    power.add(lathe({{0.0, top + 0.4}, {0.15, top + 0.4}, {0.15, top + 0.42}, {0.12, top + 0.43}, {0.12, height - 0.06}, {0.14, height - 0.05}, {0.14, height - 0.01}, {0.0, height}}, 24), x, 0);
    for (int k = 0; k < 6; ++k) steel.add(bolt(0.012), x + 0.135 * std::cos(k * 1.047), 0.135 * std::sin(k * 1.047), top + 0.42);
    black.add(tube(bezier({x, 0.12, height - 0.1}, {x, 0.4, height - 0.05}, {0.1, 0.7, top + 0.7}, {0.1, 0.62, top + 0.3}, 12), 0.018, 8));
  }
  power.add(lathe({{0.0, 0.0}, {0.1, 0.0}, {0.11, 0.01}, {0.11, 0.26}, {0.0, 0.28}}, 20), -0.15, 0.6, top + 0.52, 0, kPi / 2.0);
  parts.push_back(body.part(paint, coat)), parts.push_back(ribs.part({paint[0] * 1.15, paint[1] * 1.15, paint[2] * 1.15}, coat)), parts.push_back(power.part(yellow, coat));
  parts.push_back(steel.part(bare, {"metal_2", 0.3, 0.6})), parts.push_back(black.part(dark, {"rubber", 0.2, 0.2}));
  for (int k = 0; k < 4; ++k) {
    const double a = k * kPi / 2.0;
    parts.push_back(box((h + 0.01) * std::cos(a), (h + 0.01) * std::sin(a), 0.012, h + 0.02, 0.0, 0.25, {0.95, 0.95, 0.95}, false, a).with({"hazard.png", 0.5, 0.3}).rough(0.45));
  }
  // 조작반: 기둥 위의 상자
  const double px = front - 0.45, py = -h + 0.1;
  Pile post, face, red, green, amber;
  post.add(rounded_box(0.03, 0.03, 0.5, 0.004, 1), px, py, 0.5).add(rounded_box(0.12, 0.12, 0.006, 0.002, 1), px, py, 0.006).add(rounded_box(0.09, 0.17, 0.24, 0.012, 1), px, py, 1.2);
  face.add(rounded_box(0.002, 0.14, 0.2, 0.001, 1), px - 0.091, py, 1.2);
  const auto knob = lathe({{0.012, 0.0}, {0.012, 0.012}, {0.026, 0.014}, {0.027, 0.026}, {0.02, 0.034}, {0.0, 0.036}}, 18), button = lathe({{0.017, 0.0}, {0.017, 0.008}, {0.012, 0.012}, {0.0, 0.012}}, 14);
  red.add(knob, px - 0.093, py, 1.07, 0, -kPi / 2.0), green.add(button, px - 0.093, py + 0.06, 1.2, 0, -kPi / 2.0), red.add(button, px - 0.093, py - 0.06, 1.2, 0, -kPi / 2.0), amber.add(button, px - 0.093, py, 1.32, 0, -kPi / 2.0);
  const Surface lens{.texture = "", .gloss = 0.7, .roughness = 0.3};
  parts.push_back(post.part({0.42, 0.44, 0.46}, coat)), parts.push_back(face.part({0.75, 0.76, 0.74}, {"plastic_1", 0.3, 0.3}));
  parts.push_back(red.part({0.72, 0.05, 0.04}, lens)), parts.push_back(green.part({0.08, 0.45, 0.14}, lens));
  SolidPart lamp = amber.part({0.95, 0.55, 0.08}, lens);
  lamp.emission = 0.5;
  parts.push_back(lamp);
  for (const double s : {-1.0, 1.0}) scuffs(parts, v, 24, -h + 0.05, h - 0.05, 0.3, top - 0.1, s * (h + 0.0005), {0.33, 0.31, 0.3});
  parts.push_back(hidden(box(0, 0, h + 0.03, h + 0.065, 0.0, top, paint))), parts.push_back(hidden(box(front - 0.06, 0, 0.06, h - 0.2, 0.3, top - 0.4, paint)));
  parts.push_back(hidden(box(0, 0, 0.8, 0.8, top, 0.4, yellow))), parts.push_back(hidden(box(0, 0, 0.55, 0.15, top + 0.4, 0.4, yellow)));
  parts.push_back(hidden(box(px, py, 0.03, 0.03, 0.0, 0.96, paint))), parts.push_back(hidden(box(px, py, 0.09, 0.17, 0.96, 0.48, paint)));
  return parts;
}
}  // namespace srf_simulator
