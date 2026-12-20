#include "srf_simulator/objects/town_ground/town_ground.hpp"

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

TownGround::TownGround(double width, double depth, unsigned seed) : Solid(make_parts(width, depth, seed), 0.0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> TownGround::make_parts(double width, double depth, unsigned seed) {
  Variation v(seed);
  // 그림 한 장이 판 한 변 (그림 크기 = width). 판 윗면 3 mm
  return {box(0, 0, width / 2.0, depth / 2.0, -0.04, 0.043, v.shade({1.0, 1.0, 1.0}, 0.01), false).with({"town_ground.png", width, 0.0})};
}

}  // namespace srf_simulator
