#include "srf_simulator/objects/smoke_detector/smoke_detector.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

SmokeDetector::SmokeDetector(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

// seed 마다 모양: 둥근 돔 · 납작한 사각 몸체 · 키 큰 원통 (가운데 통풍 띠). LED 는 한 개 또는 두 개 (옆에 하나 더)
std::vector<SolidPart> SmokeDetector::make_parts(double level, unsigned seed) {
  Variation v(seed);
  const int shape = v.pick(3);
  const int leds = 1 + v.pick(2);
  const bool base_ring = v.chance(0.5);
  const Color white = v.shade({0.95, 0.94, 0.88}, 0.06);
  std::vector<SolidPart> parts;
  if (shape == 0) {  // 둥근 돔
    SolidPart body = mesh_part(srf_simulator::lathe({{0.0, -0.045}, {0.035, -0.045}, {0.055, -0.035}, {0.06, -0.01}, {0.065, 0.0}, {0.0, 0.0}}, 32), 0, 0, level, white);
    body.overhead = true;
    parts.push_back(body.with({"plastic_1", 0.1, 0.35}));
  } else if (shape == 1) {  // 납작한 사각 몸체 (둥근 모서리)
    SolidPart body = mesh_part(srf_simulator::rounded_box(0.05, 0.05, 0.02, 0.008, 3), 0, 0, level - 0.02, white);
    body.overhead = true;
    parts.push_back(body.with({"plastic_1", 0.1, 0.35}));
  } else {  // 키 큰 원통 + 가운데 통풍 띠 (어두운 고리)
    SolidPart body = mesh_part(srf_simulator::lathe({{0.0, -0.07}, {0.04, -0.07}, {0.045, -0.06}, {0.045, 0.0}, {0.0, 0.0}}, 32), 0, 0, level, white);
    SolidPart vent = mesh_part(srf_simulator::lathe({{0.045, -0.05}, {0.046, -0.05}, {0.046, -0.035}, {0.045, -0.035}}, 32), 0, 0, level, {0.5, 0.5, 0.5});
    body.overhead = vent.overhead = true;
    parts.push_back(body.with({"plastic_1", 0.1, 0.35}));
    parts.push_back(vent);
  }
  const double led_x = shape == 1 ? 0.03 : 0.0, led_z = shape == 1 ? level - 0.043 : level - 0.047;  // LED 는 몸체 아랫면에 붙는다
  SolidPart led = sphere(led_x, 0.0, 0.004, led_z, {1.0, 0.1, 0.05}, false);
  led.emission = 1.0, led.overhead = true;
  parts.push_back(led);
  if (base_ring) {  // 아랫면 둘레 고리 (몸체에서 살짝 나온 판): 천장 위 받침이 보인다
    SolidPart ring = mesh_part(srf_simulator::lathe({{0.055, -0.004}, {0.06, -0.004}, {0.06, 0.0}, {0.055, 0.0}}, 32), 0, 0, level - 0.04, {0.9, 0.9, 0.88});
    ring.overhead = true;
    parts.push_back(ring.with({"plastic_1", 0.1, 0.35}));
  }
  if (leds == 2) {  // 둘째 LED (초록 · 전원)
    SolidPart second = sphere(shape == 1 ? -led_x : -0.02, 0.0, 0.003, led_z, {0.2, 1.0, 0.3}, false);
    second.emission = 1.0, second.overhead = true;
    parts.push_back(second);
  }
  return parts;
}

}  // namespace srf_simulator
