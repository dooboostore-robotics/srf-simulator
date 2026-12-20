#include "srf_simulator/objects/wall_segment/wall_segment.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

WallSegment::WallSegment(double length, double thickness, double wall_height, std::array<double, 3> wall_color, unsigned seed)
    : Solid(worn(make_parts(length, thickness, wall_height, wall_color, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> WallSegment::make_parts(double length, double thickness, double wall_height, std::array<double, 3> wall_color, unsigned seed) {
  Variation v(seed);
  std::vector<SolidPart> parts{box(0, 0, length / 2.0, thickness / 2.0, 0.0, wall_height, v.shade(wall_color, 0.02)).with({"plaster_1", 2.0, 0.08}),
                               // 걸레받이
                               box(0, 0, length / 2.0, thickness / 2.0 + 0.006, 0.0, 0.08, {0.85, 0.85, 0.84}, false).with({"plastic_4", 0.5, 0.3})};
  for (const double side : {-1.0, 1.0}) {
    const double face = side * (thickness / 2.0 + 0.0008);
    // 칠이 벗겨져 안이 드러난 자리 (울퉁불퉁한 조각)
    for (int i = 0, n = v.pick(static_cast<int>(length / 2.0) + 2); i < n; ++i) {
      const double x = v.uniform(-length / 2.0 + 0.2, length / 2.0 - 0.2), z = v.uniform(0.1, 1.2);
      parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(v.uniform(0.04, 0.18), 0.0008, v.uniform(0.03, 0.12), 0.0006, 1), 0.006,
                                                       seed * 11U + static_cast<unsigned>(i) + (side > 0 ? 500U : 0U)),
                                x, face, z, {1.0, 1.0, 1.0})
                          .with({v.material("plaster", {2, 3, 4}), 0.6, 0.05}));
    }
    // 긁힌 자국 (가로로 긴 어두운 줄, 의자 등받이 높이)
    for (int i = 0, n = v.pick(static_cast<int>(length / 1.5) + 2); i < n; ++i) {
      parts.push_back(box(v.uniform(-length / 2.0 + 0.3, length / 2.0 - 0.3), face, v.uniform(0.08, 0.4), 0.0004, v.uniform(0.6, 1.0), v.uniform(0.003, 0.01),
                          {0.55, 0.53, 0.5}, false));
    }
  }
  return parts;
}

}  // namespace srf_simulator
