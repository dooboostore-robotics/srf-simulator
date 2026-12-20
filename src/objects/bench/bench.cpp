#include "srf_simulator/objects/bench/bench.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Bench::Bench(double length, double depth, unsigned seed) : Solid(worn(make_parts(length, depth), seed, Wear::furniture()), 25.0) {}

std::vector<SolidPart> Bench::make_parts(double length, double depth) {
  std::vector<SolidPart> parts;
  const double slat = depth / 3.0;
  for (int i = 0; i < 3; ++i) {
    parts.push_back(box(0, -depth / 2.0 + slat * (i + 0.5), length / 2.0, slat / 2.0 - 0.006, 0.41, 0.04, {0.85, 0.65, 0.45}).with({"wood_2", 0.6, 0.35}));
  }
  for (const double sx : {-1.0, 1.0}) {
    const double x = sx * (length / 2.0 - 0.12);
    for (const double sy : {-1.0, 1.0}) parts.push_back(box(x, sy * (depth / 2.0 - 0.02), 0.02, 0.015, 0.0, 0.41, {0.12, 0.12, 0.13}).with({"plastic_1", 0.3, 0.4}));
    parts.push_back(box(x, 0, 0.02, depth / 2.0, 0.37, 0.03, {0.12, 0.12, 0.13}).with({"plastic_1", 0.3, 0.4}));
  }
  return parts;
}

}  // namespace srf_simulator
