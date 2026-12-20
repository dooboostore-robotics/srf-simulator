#include "srf_simulator/objects/potted_plant/potted_plant.hpp"

#include "srf_simulator/objects/solid/pot_plant.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

PottedPlant::PottedPlant(double scale, unsigned seed) : Solid(worn(make_parts(scale, seed), seed, Wear::soft()), 7.0) {}

std::vector<SolidPart> PottedPlant::make_parts(double scale, unsigned seed) {
  Variation v(seed);
  const double s = v.jitter(scale, 0.15), pot_r = 0.18 * s, pot_h = 0.38 * s;  // 화분 크기 ±15 %
  double soil_z = 0.0;
  std::vector<SolidPart> parts = make_pot(v, pot_r, pot_h, soil_z);
  const std::vector<SolidPart> plant = make_foliage(v, seed, soil_z, pot_r, s);
  parts.insert(parts.end(), plant.begin(), plant.end());
  return parts;
}

}  // namespace srf_simulator
