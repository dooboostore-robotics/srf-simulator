#include "srf_simulator/objects/stool/stool.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Stool::Stool(double radius, double height, unsigned seed) : Solid(worn(make_parts(radius, height, seed), seed, Wear::soft()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> Stool::make_parts(double radius, double height, unsigned seed) {
  Variation v(seed);
  const Surface leather{v.material("leather", {1, 2, 3}), 0.4, 0.2};
  const Color seat = v.shade({0.55, 0.25, 0.65}, 0.08);
  std::vector<SolidPart> parts{cyl(0, 0, radius, height - 0.03, 0.03, seat).with(leather)};
  for (int i = 0; i < 3; ++i) {  // 세 다리 (금속 막대)
    const double angle = 2.0943951 * i + v.uniform(-0.1, 0.1);
    parts.push_back(cyl(0.7 * radius * std::cos(angle), 0.7 * radius * std::sin(angle), 0.008, 0.0, height - 0.03, {0.7, 0.7, 0.72}, false)
                        .with({"metal_3", 0.2, 0.5}));
  }
  for (auto& part : parts) part.sensed = false;  // 화면에만
  return parts;
}

}  // namespace srf_simulator
