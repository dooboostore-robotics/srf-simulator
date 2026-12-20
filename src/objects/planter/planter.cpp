#include "srf_simulator/objects/planter/planter.hpp"

#include "srf_simulator/objects/solid/pot_plant.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Planter::Planter(double planter_radius, double planter_height, unsigned seed) : Solid(worn(make_parts(planter_radius, planter_height, seed), seed, Wear::soft()), 6.0) {}

std::vector<SolidPart> Planter::make_parts(double planter_radius, double planter_height, unsigned seed) {
  Variation v(seed);
  double soil_z = 0.0;
  std::vector<SolidPart> parts = make_pot(v, planter_radius, planter_height * 0.55, soil_z);
  const std::vector<SolidPart> plant = make_foliage(v, seed, soil_z, planter_radius, planter_radius * 5.0);  // 기본 반지름 0.2 m 에 잎 크기 1
  parts.insert(parts.end(), plant.begin(), plant.end());
  return parts;
}

}  // namespace srf_simulator
