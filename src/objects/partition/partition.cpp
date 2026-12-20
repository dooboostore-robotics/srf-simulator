#include "srf_simulator/objects/partition/partition.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Partition::Partition(double length, unsigned seed) : Solid(worn(make_parts(length), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> Partition::make_parts(double length) {
  constexpr double kHeight = 1.3;
  const Color frame{0.78, 0.8, 0.83};
  return {box(0, 0, length / 2.0 - 0.02, 0.025, 0.05, kHeight - 0.07, {0.48, 0.56, 0.66}).with({"mesh_fabric", 0.35, 0.05}),
          lying(SolidShape::Capsule, 0, 0, kHeight - 0.02, 0.022, length, 0.0, frame).with({"brushed_metal", 0.4, 0.7}),
          cyl(-length / 2.0 + 0.02, 0, 0.022, 0.0, kHeight - 0.02, frame).with({"brushed_metal", 0.4, 0.7}),
          cyl(length / 2.0 - 0.02, 0, 0.022, 0.0, kHeight - 0.02, frame).with({"brushed_metal", 0.4, 0.7}),
          box(-length / 2.0 + 0.02, 0, 0.03, 0.18, 0.0, 0.03, {0.3, 0.3, 0.32}).with({"plastic_1", 0.3, 0.4}),
          box(length / 2.0 - 0.02, 0, 0.03, 0.18, 0.0, 0.03, {0.3, 0.3, 0.32}).with({"plastic_1", 0.3, 0.4})};
}

}  // namespace srf_simulator
