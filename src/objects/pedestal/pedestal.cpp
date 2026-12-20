#include "srf_simulator/objects/pedestal/pedestal.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Pedestal::Pedestal(unsigned seed) : Solid(worn(make_parts(seed), seed, Wear::furniture()), 12.0) {}

std::vector<SolidPart> Pedestal::make_parts(unsigned seed) {
  Variation v(seed);
  const Color white = v.shade({0.95, 0.95, 0.94}, 0.04), face = v.shade({0.9, 0.9, 0.91}, 0.04);
  std::vector<SolidPart> parts{mesh_part(srf_simulator::rounded_box(0.2, 0.25, 0.275, 0.012, 3), 0, 0, 0.05 + 0.275, white).with({v.material("plastic", {1, 4}), 0.5, 0.4}),
                               hidden(box(0, 0, 0.20, 0.25, 0.05, 0.55, white))};
  const int ajar = v.chance(0.4) ? v.pick(3) : -1;  // 덜 닫힌 서랍
  for (int i = 0; i < 3; ++i) {
    const double z = 0.07 + i * 0.175, out = i == ajar ? v.uniform(0.03, 0.12) : 0.0;
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.006 + out / 2.0, 0.235, 0.0825, 0.004, 2), 0.2 + out / 2.0, 0, z + 0.0825, face).with({"plastic", 0.5, 0.45}));
    parts.push_back(mesh_part(srf_simulator::sweep({{0.214 + out, -0.06, z + 0.13}, {0.222 + out, -0.05, z + 0.13}, {0.222 + out, 0.05, z + 0.13}, {0.214 + out, 0.06, z + 0.13}},
                                                   srf_simulator::circle_section(0.006, 10), {0, 0, 1}),
                              0, 0, 0, {0.55, 0.56, 0.58})
                        .with({"brushed_metal", 0.1, 0.8}));
  }
  if (v.chance(0.5)) {  // 흠집: 옆면 아래쪽 긁힌 자국
    parts.push_back(box(v.uniform(-0.12, 0.12), 0.2505, v.uniform(0.03, 0.08), 0.0006, 0.08 + v.uniform(0.0, 0.2), 0.004, {0.55, 0.55, 0.55}, false));
  }
  for (const double sx : {-1.0, 1.0}) {
    for (const double sy : {-1.0, 1.0}) parts.push_back(sphere(sx * 0.16, sy * 0.21, 0.025, 0.025, {0.12, 0.12, 0.13}).with({"rubber", 0.05, 0.1}));
  }
  return parts;
}

}  // namespace srf_simulator
