#include "srf_simulator/objects/pendant_light/pendant_light.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

PendantLight::PendantLight(double length, double level, double hang, unsigned seed) : Solid(worn(make_parts(length, level, hang, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None; if (Variation(seed).chance(0.9)) { emit_light(-length * 0.25, 0, level - hang - 0.1, {1.0, 0.97, 0.9}, 2.5, 5.0); emit_light(length * 0.25, 0, level - hang - 0.1, {1.0, 0.97, 0.9}, 2.5, 5.0); } }

std::vector<SolidPart> PendantLight::make_parts(double length, double level, double hang, unsigned seed) {
  Variation v(seed);
  const double z = level - v.jitter(hang, 0.05), tilt = v.uniform(-0.02, 0.02);
  const bool on = v.chance(0.9);
  SolidPart body = mesh_part(srf_simulator::sweep({{-length / 2.0, 0, z}, {length / 2.0, 0, z + tilt * length}}, srf_simulator::rounded_rect_section(0.04, 0.025, 0.018, 4), {0, 0, 1}),
                             0, 0, 0, {0.25, 0.25, 0.27});
  SolidPart diffuser = mesh_part(srf_simulator::sweep({{-length / 2.0 + 0.01, 0, z - 0.024}, {length / 2.0 - 0.01, 0, z - 0.024 + tilt * length}},
                                                      srf_simulator::rounded_rect_section(0.032, 0.003, 0.002, 2), {0, 0, 1}),
                                 0, 0, 0, {1.0, 0.98, 0.94});
  diffuser.emission = on ? 1.0 : 0.0;
  std::vector<SolidPart> parts{body.with({"metal_3", 0.3, 0.6}), diffuser};
  for (const double sx : {-1.0, 1.0}) {
    SolidPart wire = cyl(sx * length * 0.4, 0, 0.0015, z + 0.025, level - z - 0.025, {0.3, 0.3, 0.3}, false);
    SolidPart mount = mesh_part(srf_simulator::lathe({{0.0, -0.01}, {0.035, -0.01}, {0.035, 0.0}, {0.0, 0.0}}, 20), sx * length * 0.4, 0, level, {0.25, 0.25, 0.27});
    parts.push_back(wire.with({"rubber", 0.05, 0.3}));
    parts.push_back(mount.with({"plastic_3", 0.1, 0.4}));
  }
  for (auto& p : parts) p.overhead = true;
  return parts;
}

}  // namespace srf_simulator
