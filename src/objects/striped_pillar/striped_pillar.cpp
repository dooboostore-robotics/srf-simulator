#include "srf_simulator/objects/striped_pillar/striped_pillar.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

StripedPillar::StripedPillar(double radius, double height, unsigned seed)
    : Solid(worn(make_parts(radius, height, seed), seed, Wear::architecture()), 0.0) {}

std::vector<SolidPart> StripedPillar::make_parts(double radius, double height, unsigned seed) {
  Variation v(seed);
  std::vector<SolidPart> parts{cyl(0, 0, radius, 0.0, height, v.shade({0.9, 0.9, 0.9}, 0.02)).with({"stripes_red.png", 0.25, 0.1}),
                               cyl(0, 0, radius + 0.012, 0.0, 0.03, {0.5, 0.5, 0.5}).with({v.material("concrete", {1, 2, 3}), 0.5, 0.0}),
                               cyl(0, 0, radius + 0.004, height - 0.02, 0.02, {0.6, 0.6, 0.6}, false).with({v.material("metal", {2, 3, 4}), 0.3, 0.5})};
  return parts;
}

}  // namespace srf_simulator
