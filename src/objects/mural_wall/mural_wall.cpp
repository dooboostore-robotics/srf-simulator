#include "srf_simulator/objects/mural_wall/mural_wall.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

MuralWall::MuralWall(double length, double level, unsigned seed) : Solid(worn(make_parts(length, level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::Edge;
}

// seed 로 정하는 것: 마감 (아래 나무 판벽 · 전면 나무 판 · 색 띠 자리 · 벽화 그림 한 장) · 세로 판 이음 · 위 몰딩 유무
// 꾸밈은 벽 면에 붙인 얇은 판 (두께 안쪽, 발자국이 벽 두께의 5 % 를 넘지 않는다)
std::vector<SolidPart> MuralWall::make_parts(double length, double level, unsigned seed) {
  Variation v(seed);
  const int finish = v.pick(4);  // 0 나무 판벽 (아래 0.9 m) · 1 전면 나무 판 · 2 색 블록 3 장 · 3 벽화 그림
  const bool seams = v.chance(0.5), cap = v.chance(0.5);
  const Color beige{0.95, 0.9, 0.85};
  std::vector<SolidPart> parts{box(0, 0, length / 2.0, 0.05, 0.0, level, {0.95, 0.95, 0.94}).with({"plaster_wall", 2.0})};
  for (const double side : {-1.0, 1.0}) {
    const double face = side * 0.05;  // 벽 면 (깊이 절반 0.05 — 꾸밈 판은 이 면에 0.001 더 나온다)
    const double yaw = side > 0 ? 1.5707963267948966 : -1.5707963267948966;
    if (finish == 0) {  // 나무 판벽: 아래 0.9 m 판 + 위 몰딩 (그리기만)
      SolidPart panel = box(0, face, length / 2.0 - 0.1, 0.001, 0.2, level - 0.5, beige, false);
      panel.sensed = false;
      parts.push_back(panel.with({"wood_2", 1.2, 0.2}));
    } else if (finish == 1) {  // 전면 나무 판 (윗쪽 몰딩 띠 아래까지)
      SolidPart panel = box(0, face, length / 2.0, 0.001, 0.0, level - 0.03, {0.85, 0.7, 0.55}, false);
      panel.sensed = false;
      parts.push_back(panel.with({v.material("wood", {1, 2, 3, 4}), 1.2, 0.3}));
    } else if (finish == 2) {  // 색 블록 3 장 (세 칸, 사이 틈은 벽색)
      const Color blocks[] = {{0.55, 0.68, 0.6}, {0.85, 0.55, 0.42}, {0.92, 0.78, 0.36}};
      const double w = (length - 0.2) / 3.0;
      for (int i = 0; i < 3; ++i) {
        const double x = -length / 2.0 + 0.1 + w * (i + 0.5);
        SolidPart block = box(x, face, w / 2.0 - 0.02, 0.001, 0.0, level - 0.03, v.shade(blocks[i], 0.03), false);
        block.sensed = false;
        parts.push_back(block.with({"plastic_1", 0.4, 0.1}));
      }
    } else {  // 벽화: 벽 가운데 한 장짜리 그림 (그림 가장자리 = 벽 가장자리 안쪽 0.3 m)
      const double w = length - 0.6, h = level * 0.6;
      parts.push_back(mesh_part(image_quad(w, h), 0, face + side * 0.001, level * 0.5, {1.0, 1.0, 1.0}, yaw).with({"leaves", 1.0, 0.05}));
    }
    if (seams && finish != 3) {  // 판 이음 (세로 얇은 홈, 1.2 m 간격)
      for (double x = -length / 2.0 + 1.2; x < length / 2.0 - 0.3; x += 1.2) {
        SolidPart seam = box(x, face, 0.0018, 0.0006, 0.0, level, {0.6, 0.6, 0.58}, false).rough(roughness::kPaint);
        seam.sensed = false;
        parts.push_back(seam);
      }
    }
    if (cap) {  // 위 몰딩 띠
      SolidPart molding = box(0, face, length / 2.0, 0.0015, level - 0.04, 0.03, {0.75, 0.62, 0.48}, false);
      molding.sensed = false;
      parts.push_back(molding.with({"wood_2", 1.2, 0.3}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
