#include "srf_simulator/objects/crate/crate.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Crate::Crate(double side, double crate_height, unsigned seed) : Solid(worn(make_parts(side, crate_height), seed, Wear::furniture()), 8.0) {}

std::vector<SolidPart> Crate::make_parts(double side, double crate_height) {
  const double h = side / 2.0;
  const Color pine{0.88, 0.7, 0.48}, dark{0.62, 0.45, 0.28};
  std::vector<SolidPart> parts{box(0, 0, h - 0.012, h - 0.012, 0.0, crate_height, {0.55, 0.42, 0.28}).with({"wood", 0.5, 0.2})};
  constexpr int kPlanks = 3;
  const double plank = crate_height / kPlanks;
  for (int i = 0; i < kPlanks; ++i) {
    const double z = i * plank + 0.004;
    for (const double sign : {-1.0, 1.0}) {
      parts.push_back(box(sign * (h - 0.006), 0, 0.006, h - 0.02, z, plank - 0.008, pine, false).with({"wood", 0.45, 0.25}));
      parts.push_back(box(0, sign * (h - 0.006), h - 0.02, 0.006, z, plank - 0.008, pine, false).with({"wood", 0.45, 0.25}));
    }
  }
  for (const double sx : {-1.0, 1.0}) {
    for (const double sy : {-1.0, 1.0}) parts.push_back(box(sx * (h - 0.02), sy * (h - 0.02), 0.022, 0.022, 0.0, crate_height, dark, false).with({"wood", 0.4, 0.2}));
  }
  return parts;
}

}  // namespace srf_simulator
