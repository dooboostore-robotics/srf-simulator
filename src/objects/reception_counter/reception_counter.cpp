#include "srf_simulator/objects/reception_counter/reception_counter.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


ReceptionCounter::ReceptionCounter(double length, double depth, unsigned seed) : Solid(worn(make_parts(length, depth, seed), seed, Wear::furniture()), 80.0) {}

std::vector<SolidPart> ReceptionCounter::make_parts(double length, double depth, unsigned seed) {
  Variation v(seed);
  const Color white = v.shade({0.96, 0.96, 0.95}, 0.03), wood = v.shade({1.0, 0.92, 0.85}, 0.05);
  std::vector<SolidPart> parts{mesh_part(srf_simulator::rounded_box(length / 2.0, depth / 2.0, 0.525, 0.03, 4), 0, 0, 0.525, white).with({"plastic", 1.0, 0.3}),
                               hidden(box(0, 0, length / 2.0, depth / 2.0, 0.0, 1.09, white)),
                               mesh_part(srf_simulator::rounded_box(length / 2.0 + 0.04, depth / 2.0 + 0.05, 0.02, 0.015, 3), 0, 0, 1.07, wood).with({v.material("wood", {1, 2, 3, 4}), 1.0, 0.45})};
  for (int i = 0, n = v.pick(3); i < n; ++i) {  // 앞면 (−y) 발에 차인 자국
    parts.push_back(box(v.uniform(-length / 2.0 + 0.2, length / 2.0 - 0.2), -depth / 2.0 - 0.0005, v.uniform(0.02, 0.07), 0.0006, v.uniform(0.05, 0.25), v.uniform(0.01, 0.04),
                        {0.6, 0.6, 0.6}, false));
  }
  return parts;
}

}  // namespace srf_simulator
