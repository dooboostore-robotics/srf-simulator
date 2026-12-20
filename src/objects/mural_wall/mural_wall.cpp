#include "srf_simulator/objects/mural_wall/mural_wall.hpp"

#include "srf_simulator/objects/solid/wear.hpp"


namespace srf_simulator {

MuralWall::MuralWall(double length, double level, unsigned seed) : Solid(worn(make_parts(length, level), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> MuralWall::make_parts(double length, double level) {
  return {box(0, 0, length / 2.0, 0.05, 0.0, level, {0.95, 0.95, 0.94}).with({"plaster_wall", 2.0}),
          box(0, 0.052, length / 2.0 - 0.1, 0.004, 0.2, level - 0.5, {0.95, 0.9, 0.85}, false).with({"wood_2", 1.2, 0.2})};  // 나무 마감 패널
}

}  // namespace srf_simulator
