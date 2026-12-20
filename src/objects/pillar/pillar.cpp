#include "srf_simulator/objects/pillar/pillar.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Pillar::Pillar(double pillar_radius, double pillar_height, unsigned seed) : Solid(worn(make_parts(pillar_radius, pillar_height), seed, Wear::architecture()), 0) {}

std::vector<SolidPart> Pillar::make_parts(double pillar_radius, double pillar_height) {
  return {cyl(0, 0, pillar_radius, 0.0, pillar_height, {0.82, 0.82, 0.8}).with({"plaster_wall", 1.2, 0.08}),
          cyl(0, 0, pillar_radius * 1.06, 0.0, 0.1, {0.35, 0.35, 0.36}, false).with({"plastic_1", 0.3, 0.3})};
}

}  // namespace srf_simulator
