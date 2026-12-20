#include "srf_simulator/objects/hedge/hedge.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Hedge::Hedge(double length, double height, double thickness, unsigned seed)
    : Solid(worn(make_parts(length, height, thickness, seed), seed, Wear::soft()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> Hedge::make_parts(double length, double height, double thickness, unsigned seed) {
  Variation v(seed);
  return {box(0, 0, length / 2.0, thickness / 2.0, 0.0, height, v.shade({0.7, 0.9, 0.7}, 0.08)).with({"leaves", 0.4, 0.05})};
}

}  // namespace srf_simulator
