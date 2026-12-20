#include "srf_simulator/objects/pedestal/pedestal.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Pedestal::Pedestal(unsigned seed) : Solid(worn(make_parts(seed), seed, Wear::furniture()), 12.0) {}

// seed 마다 고르는 구조: 서랍 2 ~ 4 단 · 손잡이 (막대 · 움푹 · 노브) · 받침 (바퀴 · 걸레받이) · 덜 닫힌 서랍
std::vector<SolidPart> Pedestal::make_parts(unsigned seed) {
  Variation v(seed);
  const Color white = v.shade({0.95, 0.95, 0.94}, 0.04), face = v.shade({0.9, 0.9, 0.91}, 0.04), dark{0.12, 0.12, 0.13};
  const int drawers = 2 + v.pick(3), handle = v.pick(3);
  const bool casters = v.chance(0.6);
  const double base = casters ? 0.05 : 0.06, body_h = 0.6 - base, pitch = (0.5 - 0.0) / drawers;
  std::vector<SolidPart> parts{mesh_part(srf_simulator::rounded_box(0.2, 0.25, body_h / 2.0, 0.012, 3), 0, 0, base + body_h / 2.0, white).with({v.material("plastic", {1, 4}), 0.5, 0.4}),
                               hidden(box(0, 0, 0.20, 0.25, base, body_h, white))};
  const int ajar = v.chance(0.4) ? v.pick(drawers) : -1;  // 덜 닫힌 서랍
  for (int i = 0; i < drawers; ++i) {
    const double z = base + 0.02 + i * pitch, out = i == ajar ? v.uniform(0.03, 0.12) : 0.0;
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.006 + out / 2.0, 0.235, pitch / 2.0 - 0.004, 0.004, 2), 0.2 + out / 2.0, 0, z + pitch / 2.0, face).with({"plastic", 0.5, 0.45}));
    if (handle == 0) {  // 막대 손잡이
      parts.push_back(mesh_part(srf_simulator::sweep({{0.214 + out, -0.06, z + pitch / 2.0}, {0.222 + out, -0.05, z + pitch / 2.0}, {0.222 + out, 0.05, z + pitch / 2.0}, {0.214 + out, 0.06, z + pitch / 2.0}},
                                                     srf_simulator::circle_section(0.006, 10), {0, 0, 1}),
                                0, 0, 0, {0.55, 0.56, 0.58})
                          .with({"brushed_metal", 0.1, 0.8}));
    } else if (handle == 1) {  // 움푹 파인 손잡이
      parts.push_back(box(0.2 + out, 0, 0.002, 0.05, z + pitch / 2.0 - 0.006, 0.012, dark, false));
    } else {  // 노브
      parts.push_back(sphere(0.21 + out, 0, 0.012, z + pitch / 2.0, dark, false).with({"plastic_1", 0.3, 0.5}));
    }
  }
  if (v.chance(0.5)) {  // 흠집: 옆면 아래쪽 긁힌 자국
    parts.push_back(box(v.uniform(-0.12, 0.12), 0.2505, v.uniform(0.03, 0.08), 0.0006, 0.08 + v.uniform(0.0, 0.2), 0.004, {0.55, 0.55, 0.55}, false));
  }
  if (casters) {  // 바퀴 네 개
    for (const double sx : {-1.0, 1.0}) {
      for (const double sy : {-1.0, 1.0}) parts.push_back(sphere(sx * 0.16, sy * 0.21, 0.025, 0.025, dark).with({"rubber", 0.05, 0.1}));
    }
  } else {  // 걸레받이: 몸통 안쪽으로 들어간 검은 받침
    parts.push_back(box(0, 0, 0.17, 0.22, 0.0, base, dark).with({"plastic_1", 0.3, 0.4}));
  }
  return parts;
}

}  // namespace srf_simulator
