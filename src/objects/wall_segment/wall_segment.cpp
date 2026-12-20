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
  // 벽 마감 (seed 마다 다르다): 0 칠한 벽 · 1 나무 판벽 (아래 1 m, 위에 가로 몰딩) · 2 색 띠 (1.1 m 높이에 띠) · 면마다 세로 이음 (판 자국) 유무
  const int finish = v.pick(3);
  const bool seams = v.chance(0.5);
  for (const double side : {-1.0, 1.0}) {
    const double face = side * (thickness / 2.0 + 0.0008);
    if (finish == 1) {  // 나무 판벽: 아래 0.9 m 판 + 위 몰딩 띠 (그리기만 — 벽 몸은 그대로)
      SolidPart panel = box(0, side * (thickness / 2.0 + 0.002), length / 2.0, 0.002, 0.08, 0.92, v.shade({0.6, 0.45, 0.3}, 0.04), false);
      panel.sensed = false;
      parts.push_back(panel.with({v.material("wood", {1, 2, 3, 4}), 1.2, 0.3}));
      SolidPart cap = box(0, side * (thickness / 2.0 + 0.004), length / 2.0, 0.004, 0.98, 0.03, {0.7, 0.55, 0.4}, false);
      cap.sensed = false;
      parts.push_back(cap.with({v.material("wood", {1, 2, 3, 4}), 1.2, 0.3}));
    } else if (finish == 2) {  // 색 띠: 1.1 m 자리 얇은 띠
      SolidPart band = box(0, side * (thickness / 2.0 + 0.002), length / 2.0, 0.002, 1.05, 0.08, {0.55, 0.7, 0.6}, false);
      band.sensed = false;
      parts.push_back(band);
    }
    if (seams) {  // 판 이음 (세로 얇은 홈, 1.2 m 간격)
      for (double x = -length / 2.0 + 1.2; x < length / 2.0 - 0.3; x += 1.2) {
        SolidPart seam = box(x, side * (thickness / 2.0 + 0.0012), 0.0018, 0.0006, 0.0, wall_height, {0.6, 0.6, 0.58}, false);
        seam.sensed = false;
        parts.push_back(seam);
      }
    }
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
