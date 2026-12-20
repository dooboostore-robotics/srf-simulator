#include "srf_simulator/objects/smoke_detector/smoke_detector.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

SmokeDetector::SmokeDetector(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> SmokeDetector::make_parts(double level, unsigned seed) {
  Variation v(seed);
  SolidPart body = mesh_part(srf_simulator::lathe({{0.0, -0.045}, {0.035, -0.045}, {0.055, -0.035}, {0.06, -0.01}, {0.065, 0.0}, {0.0, 0.0}}, 32), 0, 0, level,
                             v.shade({0.95, 0.94, 0.88}, 0.06));
  body.overhead = true;
  SolidPart led = sphere(0.03, 0, 0.004, level - 0.04, {1.0, 0.1, 0.05}, false);
  led.emission = 1.0, led.overhead = true;
  return {body.with({"plastic_1", 0.1, 0.35}), led};
}

}  // namespace srf_simulator
