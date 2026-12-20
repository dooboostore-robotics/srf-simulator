#include "srf_simulator/objects/parquet_floor/parquet_floor.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

ParquetFloor::ParquetFloor(double width, double depth, unsigned seed) : Solid(worn(make_parts(width, depth, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> ParquetFloor::make_parts(double width, double depth, unsigned seed) {
  Variation v(seed);
  // 윗면 z = 3 mm (기본 바닥 · 격자보다 살짝 위)
  return {box(0, 0, width / 2.0, depth / 2.0, -0.04, 0.043, v.shade({0.97, 0.94, 0.9}, 0.05), false).with({v.material("floor", {1, 2, 4}), 1.6, 0.25})};
}

}  // namespace srf_simulator
