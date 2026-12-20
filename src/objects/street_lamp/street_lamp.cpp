#include "srf_simulator/objects/street_lamp/street_lamp.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

StreetLamp::StreetLamp(double height, unsigned seed) : Solid(worn(make_parts(height, seed), seed, Wear::metal()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> StreetLamp::make_parts(double height, unsigned seed) {
  Variation v(seed);
  std::vector<SolidPart> parts{cyl(0, 0, 0.09, 0.0, 0.04, {0.45, 0.45, 0.47}).with({"metal_3", 0.2, 0.5}),  // 받침 (밑 판)
                               cyl(0, 0, 0.035, 0.04, height - 0.04, {1.0, 1.0, 1.0}).with({"stripes_red.png", 0.2, 0.2})};  // 기둥
  parts.push_back(box(0.1, 0, 0.1, 0.012, height - 0.12, 0.025, {0.2, 0.2, 0.22}, false).with({"metal_2", 0.3, 0.5}));  // 팔 (앞으로)
  SolidPart lamp = cyl(0.2, 0, 0.06, height - 0.2, 0.06, {0.96, 0.96, 0.92}, false).with({"plastic_1", 0.2, 0.6});
  lamp.emission = 0.5 + 0.2 * v.uniform(0.0, 1.0);  // 등 (흰 빛 갓 — 켜진 것처럼)
  parts.push_back(lamp);
  return parts;
}

}  // namespace srf_simulator
