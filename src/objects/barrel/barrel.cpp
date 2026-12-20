#include "srf_simulator/objects/barrel/barrel.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Barrel::Barrel(double barrel_radius, double barrel_height, unsigned seed) : Solid(worn(make_parts(barrel_radius, barrel_height), seed, Wear::metal()), 20.0) {}

std::vector<SolidPart> Barrel::make_parts(double barrel_radius, double barrel_height) {
  const double r = barrel_radius, h = barrel_height;
  const Color paint{0.12, 0.30, 0.62}, rim{0.10, 0.25, 0.52};
  return {cyl(0, 0, r, 0.0, h - 0.015, paint).with({"plastic", 0.5, 0.55}),
          cyl(0, 0, r * 1.025, h / 3.0 - 0.012, 0.024, rim, false).with({"plastic_1", 0.3, 0.5}),
          cyl(0, 0, r * 1.025, 2.0 * h / 3.0 - 0.012, 0.024, rim, false).with({"plastic_1", 0.3, 0.5}),
          cyl(0, 0, r * 1.015, h - 0.03, 0.03, rim, false).with({"plastic_1", 0.3, 0.5}),
          cyl(0, 0, r * 0.96, h - 0.015, 0.012, {0.16, 0.34, 0.66}, false).with({"brushed_metal", 0.4, 0.4}),
          cyl(r * 0.55, 0, 0.03, h - 0.005, 0.015, {0.6, 0.6, 0.62}, false).with({"brushed_metal", 0.1, 0.7})};
}

}  // namespace srf_simulator
