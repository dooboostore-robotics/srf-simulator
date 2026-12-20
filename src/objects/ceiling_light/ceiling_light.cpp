#include "srf_simulator/objects/ceiling_light/ceiling_light.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

CeilingLight::CeilingLight(double level, unsigned seed) : Solid(worn(make_parts(level), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
  emit_light(0, 0, level - 0.25, {1.0, 0.96, 0.88}, 5.0, 8.0);  // 따뜻한 흰빛
}

std::vector<SolidPart> CeilingLight::make_parts(double level) {
  return {box(0, 0, 0.33, 0.33, level - 0.02, 0.02, {0.75, 0.76, 0.78}, false, 0.0, true).with({"brushed_metal", 0.3, 0.6}),
          [&] {
            SolidPart panel = box(0, 0, 0.30, 0.30, level - 0.025, 0.006, {1.0, 0.98, 0.93}, false, 0.0, true);
            panel.emission = 1.0;  // 빛나는 확산판
            return panel;
          }()};
}

}  // namespace srf_simulator
