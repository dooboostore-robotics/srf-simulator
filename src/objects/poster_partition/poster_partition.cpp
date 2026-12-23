#include "srf_simulator/objects/poster_partition/poster_partition.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

PosterPartition::PosterPartition(double length, double wall_height, unsigned seed)
    : Solid(worn(make_parts(length, wall_height, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

// seed 로 정하는 것: 포스터 방향 (가로 · 세로) · 장수 (1 장 또는 양끝 2 장) · 틀 (없음 · 노란 넓은 틀 · 검은 얇은 틀) · 걸레받이 색 (남색 · 회색)
std::vector<SolidPart> PosterPartition::make_parts(double length, double wall_height, unsigned seed) {
  Variation v(seed);
  constexpr double kThick = 0.05;
  const bool portrait = v.chance(0.5);
  const double pw = portrait ? 0.24 : 0.4, ph = portrait ? 0.4 : 0.24;  // 포스터 폭 (벽 방향) · 높이
  const int frame = v.pick(3);  // 0 없음 · 1 노란 넓은 틀 · 2 검은 얇은 틀
  const int count = v.pick(2) + 1;
  const bool navy = v.chance(0.5);
  const double zc = wall_height * 0.3;  // 포스터 가운데 높이
  const double fw = frame == 1 ? 0.025 : 0.008;
  const Color frame_color = frame == 1 ? Color{0.95, 0.8, 0.2} : Color{0.12, 0.12, 0.12};
  std::vector<SolidPart> parts{box(0, 0, length / 2.0, kThick / 2.0, 0.0, wall_height, v.shade({0.95, 0.92, 0.85}, 0.03)).with({"plaster_2", 1.5, 0.08})};
  const Color skirt = navy ? Color{0.25, 0.3, 0.5} : Color{0.5, 0.5, 0.5};
  for (const double side : {-1.0, 1.0}) {
    const double face = side * (kThick / 2.0 + 0.002);
    parts.push_back(box(0, face, length / 2.0, 0.002, 0.0, 0.10, skirt, false).with({navy ? "plastic_4" : "plastic_1", 0.4, 0.2}));  // 걸레받이
    for (int i = 0; i < count; ++i) {
      const double px = count == 1 ? length / 2.0 - 0.45 : (i == 0 ? -(length / 2.0 - 0.45) : length / 2.0 - 0.45);  // 긴 끝에서 45 cm 안쪽
      parts.push_back(mesh_part(image_quad(pw, ph), px, face, zc, {1.0, 1.0, 1.0}, side > 0 ? 1.5707963267948966 : -1.5707963267948966).with({"poster.png", 1.0, 0.1}).rough(roughness::kPaper));
      if (frame != 0) {  // 틀 4 쪽 (그리기만)
        const double ffw = fw;
        parts.push_back(box(px, face, pw / 2.0 + ffw, 0.002, zc + ph / 2.0, ffw, frame_color, false).with({"plastic_1", 0.4, 0.4}));
        parts.push_back(box(px, face, pw / 2.0 + ffw, 0.002, zc - ph / 2.0 - ffw, ffw, frame_color, false).with({"plastic_1", 0.4, 0.4}));
        for (const double s : {-1.0, 1.0}) {
          parts.push_back(box(px + s * (pw / 2.0 + ffw / 2.0), face, ffw / 2.0, 0.002, zc - ph / 2.0, ph, frame_color, false).with({"plastic_1", 0.4, 0.4}));
        }
      }
    }
  }
  return parts;
}

}  // namespace srf_simulator
