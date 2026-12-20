#include "srf_simulator/objects/gabion/gabion.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Gabion::Gabion(double length, double depth, double height, unsigned seed) : Solid(worn(make_parts(length, depth, height, seed), seed, Wear::metal()), 400.0) {}

std::vector<SolidPart> Gabion::make_parts(double length, double depth, double height, unsigned seed) {
  Variation v(seed);
  const Color wire{0.55, 0.56, 0.58};
  std::vector<SolidPart> parts{hidden(box(0, 0, length / 2.0, depth / 2.0, 0.0, height, wire))};
  // 앞 · 뒤 면에 보이는 돌들 (속은 보이지 않으니 겉만 채운다)
  for (const double side : {-1.0, 1.0}) {
    for (double z = 0.06; z < height - 0.04; z += 0.09) {
      for (double x = -length / 2.0 + 0.06; x < length / 2.0 - 0.04; x += v.uniform(0.08, 0.12)) {
        const double r = v.uniform(0.04, 0.065);
        parts.push_back(mesh_part(srf_simulator::lumpy_sphere(r, 0.35, v.pick(100000), 6), x, side * (depth / 2.0 - r * 0.6), z + v.uniform(-0.02, 0.02),
                                  v.shade({0.6, 0.58, 0.54}, 0.18), v.uniform(0.0, 6.28))
                            .with({"gravel", 0.15, 0.1}));
      }
    }
  }
  // 철망: 가로 · 세로 철사
  for (const double side : {-1.0, 1.0}) {
    for (double z = 0.0; z <= height + 1e-6; z += height / 6.0) {
      parts.push_back(mesh_part(srf_simulator::sweep({{-length / 2.0, side * depth / 2.0, z}, {length / 2.0, side * depth / 2.0, z}}, srf_simulator::circle_section(0.004, 6), {0, 0, 1}),
                                0, 0, 0, wire)
                          .with({"brushed_metal", 0.1, 0.6}));
    }
    for (double x = -length / 2.0; x <= length / 2.0 + 1e-6; x += 0.15) {
      parts.push_back(mesh_part(srf_simulator::sweep({{x, side * depth / 2.0, 0.0}, {x, side * depth / 2.0, height}}, srf_simulator::circle_section(0.004, 6), {1, 0, 0}), 0, 0, 0, wire)
                          .with({"brushed_metal", 0.1, 0.6}));
    }
  }
  parts.push_back(box(0, 0, length / 2.0 - 0.02, depth / 2.0 - 0.02, height - 0.03, 0.03, {0.9, 0.88, 0.85}, false).with({"soil", 0.6, 0.05}));  // 위 흙
  return parts;
}

}  // namespace srf_simulator
