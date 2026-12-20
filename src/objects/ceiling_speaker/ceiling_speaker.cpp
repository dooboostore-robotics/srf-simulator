#include "srf_simulator/objects/ceiling_speaker/ceiling_speaker.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

CeilingSpeaker::CeilingSpeaker(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> CeilingSpeaker::make_parts(double level, unsigned seed) {
  Variation v(seed);
  SolidPart rim = mesh_part(srf_simulator::lathe({{0.0, -0.006}, {0.1, -0.006}, {0.11, -0.002}, {0.11, 0.0}, {0.0, 0.0}}, 36), 0, 0, level, v.shade({0.93, 0.93, 0.92}, 0.04));
  SolidPart grill = mesh_part(srf_simulator::lathe({{0.0, -0.012}, {0.09, -0.008}, {0.0, -0.008}}, 36), 0, 0, level, {0.88, 0.88, 0.88});
  rim.overhead = grill.overhead = true;
  return {rim.with({"plastic_1", 0.1, 0.35}), grill.with({"metal_2", 0.03, 0.4})};
}

}  // namespace srf_simulator
