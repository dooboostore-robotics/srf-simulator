#include "srf_simulator/objects/sprinkler/sprinkler.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

Sprinkler::Sprinkler(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::metal()), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> Sprinkler::make_parts(double level, unsigned seed) {
  Variation v(seed);
  const Color brass = v.shade({0.85, 0.72, 0.4}, 0.1);
  SolidPart rose = mesh_part(srf_simulator::lathe({{0.0, -0.008}, {0.035, -0.006}, {0.04, 0.0}, {0.0, 0.0}}, 24), 0, 0, level, {0.92, 0.92, 0.9});
  SolidPart head = mesh_part(srf_simulator::lathe({{0.008, -0.04}, {0.012, -0.035}, {0.01, -0.012}, {0.014, -0.008}, {0.0, -0.008}}, 16), 0, 0, level, brass);
  SolidPart bulb = sphere(0, 0, 0.004, level - 0.025, {0.9, 0.1, 0.08}, false);
  SolidPart deflector = mesh_part(srf_simulator::lathe({{0.0, -0.048}, {0.018, -0.046}, {0.018, -0.044}, {0.0, -0.042}}, 20), 0, 0, level, brass);
  for (SolidPart* p : {&rose, &head, &bulb, &deflector}) p->overhead = true;
  return {rose.with({"plastic_1", 0.1, 0.3}), head.with({"metal_3", 0.05, 0.8}), bulb.with({"plastic_1", 0.3, 0.9}), deflector.with({"metal_3", 0.05, 0.8})};
}

}  // namespace srf_simulator
