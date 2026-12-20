#include "srf_simulator/objects/acoustic_ceiling/acoustic_ceiling.hpp"

#include "srf_simulator/objects/solid/wear.hpp"


namespace srf_simulator {

AcousticCeiling::AcousticCeiling(double width, double depth, double level, unsigned seed) : Solid(worn(make_parts(width, depth, level), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> AcousticCeiling::make_parts(double width, double depth, double level) {
  return {box(0, 0, width / 2.0, depth / 2.0, level, 0.05, {1.0, 1.0, 1.0}, false, 0.0, true).with({"plaster_ceiling", 2.0})};
}

}  // namespace srf_simulator
