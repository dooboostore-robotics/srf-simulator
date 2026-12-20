#include "srf_simulator/objects/ceiling_diffuser/ceiling_diffuser.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

CeilingDiffuser::CeilingDiffuser(double level, unsigned seed) : Solid(worn(make_parts(level), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> CeilingDiffuser::make_parts(double level) {
  const Color white{0.93, 0.93, 0.94};
  const Surface paint{"plastic_3", 0.3, 0.3};  // 흰 분체 도장 금속
  return {cyl(0, 0, 0.30, level - 0.015, 0.015, white, false, true).with(paint), cyl(0, 0, 0.24, level - 0.03, 0.015, {0.88, 0.88, 0.9}, false, true).with(paint),
          cyl(0, 0, 0.18, level - 0.045, 0.015, {0.84, 0.84, 0.86}, false, true).with(paint), cyl(0, 0, 0.12, level - 0.06, 0.015, white, false, true).with(paint)};
}

}  // namespace srf_simulator
