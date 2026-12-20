#include "srf_simulator/objects/olive_tree/olive_tree.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


OliveTree::OliveTree(unsigned seed) : Solid(worn(make_parts(seed), seed, Wear::soft()), 60.0) {}

std::vector<SolidPart> OliveTree::make_parts(unsigned seed) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  const Color bark = v.shade({0.5, 0.42, 0.34}, 0.1), leaf = v.shade({0.62, 0.78, 0.5}, 0.1);
  const double lean = v.uniform(-0.25, 0.25);
  std::vector<SolidPart> parts{mesh_part(srf_simulator::sweep(srf_simulator::bezier({0, 0, 0}, {0.05, 0, 0.5}, {lean, 0.05, 1.0}, {lean * 1.2, 0.0, 1.4}, 20),
                                                              srf_simulator::circle_section(0.045, 12), {1, 0, 0}),
                                         0, 0, 0, bark)
                                   .with({"wood", 0.3, 0.1}),
                               // 무거운 화분 (나무가 쓰러지지 않게 아래에 무게)
                               mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.22, 0.0}, {0.26, 0.42}, {0.28, 0.45}, {0.0, 0.45}}), 0, 0, 0, v.shade({0.35, 0.33, 0.32}, 0.1))
                                   .with({v.material("concrete", {1, 2}), 0.4, 0.1}),
                               hidden(cyl(0, 0, 0.26, 0.0, 0.45, bark))};
  for (int i = 0, n = 5 + v.pick(4); i < n; ++i) {
    const double a = v.uniform(0.0, 2.0 * kPi), r = v.uniform(0.15, 0.45), z = v.uniform(1.25, 2.1), size = v.uniform(0.2, 0.32);
    parts.push_back(mesh_part(srf_simulator::sweep({{lean * 1.1, 0, 1.3}, {lean + r * std::cos(a) * 0.7, r * std::sin(a) * 0.7, z - size * 0.5}}, srf_simulator::circle_section(0.015, 8),
                                                   {1, 0, 0}),
                              0, 0, 0, bark)
                        .with({"wood", 0.3, 0.1}));
    parts.push_back(mesh_part(srf_simulator::lumpy_sphere(size, 0.35, seed * 19U + static_cast<unsigned>(i), 9), lean + r * std::cos(a), r * std::sin(a), z, v.shade(leaf, 0.1), a)
                        .with({"leaves", 0.35, 0.05}));
  }
  return parts;
}

}  // namespace srf_simulator
