#include "srf_simulator/objects/glass_partition/glass_partition.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

GlassPartition::GlassPartition(double length, double level, unsigned seed) : Solid(worn(make_parts(length, level), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> GlassPartition::make_parts(double length, double level) {
  const Color alu{0.78, 0.8, 0.83};
  const Surface metal{"brushed_metal", 0.4, 0.7};
  std::vector<SolidPart> parts{box(0, 0, length / 2.0, 0.006, 0.05, level - 0.05, {0.72, 0.84, 0.88}).with({"plastic_1", 0.3, 1.0}),
                               box(0, 0, length / 2.0, 0.03, 0.0, 0.05, alu).with(metal), box(0, 0, length / 2.0, 0.03, level, 0.04, alu).with(metal)};
  for (double x = -length / 2.0; x <= length / 2.0 + 1e-6; x += 1.2) parts.push_back(cyl(x, 0, 0.02, 0.05, level - 0.05, alu).with(metal));
  return parts;
}

}  // namespace srf_simulator
