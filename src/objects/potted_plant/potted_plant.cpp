#include "srf_simulator/objects/potted_plant/potted_plant.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


PottedPlant::PottedPlant(double scale, unsigned seed) : Solid(worn(make_parts(scale, seed), seed, Wear::soft()), 7.0) {}

std::vector<SolidPart> PottedPlant::make_parts(double scale, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  const double s = v.jitter(scale, 0.15), pot_h = 0.38 * s, pot_r = 0.18 * s;
  const Color clay = v.shade({0.72, 0.38, 0.24}, 0.08), green = v.shade({0.42, 0.75, 0.35}, 0.12);
  std::vector<SolidPart> parts{
      mesh_part(srf_simulator::lathe({{0.0, 0.0}, {pot_r * 0.75, 0.0}, {pot_r * 0.9, pot_h * 0.5}, {pot_r, pot_h * 0.92}, {pot_r * 1.08, pot_h * 0.94}, {pot_r * 1.08, pot_h},
                                      {pot_r * 0.95, pot_h}, {pot_r * 0.95, pot_h * 0.95}, {0.0, pot_h * 0.95}}),
                0, 0, 0, clay)
          .with({"terracotta", 0.35, 0.1}),
      hidden(cyl(0, 0, pot_r, 0.0, pot_h + 0.6 * s, clay))};
  for (int i = 0, n = 3 + v.pick(4); i < n; ++i) {
    const double a = v.uniform(0.0, 2.0 * kPi), r = v.uniform(0.0, pot_r * 1.1), size = v.uniform(0.14, 0.24) * s;
    parts.push_back(mesh_part(srf_simulator::lumpy_sphere(size, 0.3, seed * 13U + static_cast<unsigned>(i), 10), r * std::cos(a), r * std::sin(a),
                              pot_h + size * 0.8 + v.uniform(0.0, 0.35) * s, v.shade(green, 0.1), a)
                        .with({"leaves", 0.3, 0.05}));
  }
  for (int i = 0, n = v.pick(4); i < n; ++i) {  // 떨어진 잎
    const double a = v.uniform(0.0, 2.0 * kPi), r = pot_r * v.uniform(1.3, 2.5);
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(0.03, 0.015, 0.001, 0.0008, 1), 0.004, seed * 17U + static_cast<unsigned>(i)),
                              r * std::cos(a), r * std::sin(a), 0.005, v.shade({0.55, 0.6, 0.25}, 0.2), a));
  }
  return parts;
}

}  // namespace srf_simulator
