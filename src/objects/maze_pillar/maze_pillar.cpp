#include "srf_simulator/objects/maze_pillar/maze_pillar.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

MazePillar::MazePillar(Kind kind, double size, double pillar_height, unsigned seed) : Solid(worn(make_parts(kind, size, pillar_height, seed), seed, Wear::plastic()), 0.0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> MazePillar::make_parts(Kind kind, double size, double pillar_height, unsigned seed) {
  Variation v(seed);
  const double h = size / 2.0;
  if (kind == Kind::Connector) {
    std::vector<SolidPart> parts{box(0, 0, h, h, 0.0, pillar_height, v.shade({0.08, 0.22, 0.92}, 0.04)).with({"plastic_1", 0.05, 0.7})};
    // 판을 무는 나사 머리 (지름 5 mm): 네 면 중 몇 면에 위 · 아래로
    const double face = h + 0.0006;
    const std::array<std::array<double, 3>, 4> faces{{{face, 0.0, 0.0}, {-face, 0.0, 3.14159265358979323846}, {0.0, face, 1.5707963267948966}, {0.0, -face, -1.5707963267948966}}};
    for (const auto& f : faces) {
      if (!v.chance(0.6)) continue;
      for (const double z : {v.uniform(0.03, 0.06), pillar_height - v.uniform(0.03, 0.06)})
        parts.push_back(lying(SolidShape::Cylinder, f[0], f[1], z, 0.0025, 0.0012, f[2], {0.62, 0.63, 0.65}, false).with({"brushed_metal", 0.02, 1.0}).metal());
    }
    return parts;
  }
  std::vector<SolidPart> parts{box(0, 0, h, h, 0.0, pillar_height, v.shade({0.78, 0.80, 0.83}, 0.03)).with({"brushed_metal", 0.1, 1.2}).metal()};
  const double groove = size * 0.2, inset = h + 0.0005;  // 홈: 폭 = 한 변의 1/5, 면에서 살짝 밖에 어두운 띠로
  const Color slot{0.30, 0.31, 0.33};
  // 홈 (압출 알루미늄 프로파일): 면마다 있거나 없다 — 한 면은 막혀 매끈하고, 다른 면은 홈이 뚫려 있다 (절단 · 재고 프로파일이 섞여 있다)
  if (v.chance(0.7)) parts.push_back(box(inset, 0, 0.0005, groove / 2.0, 0.0, pillar_height, slot, false));
  if (v.chance(0.7)) parts.push_back(box(-inset, 0, 0.0005, groove / 2.0, 0.0, pillar_height, slot, false));
  if (v.chance(0.7)) parts.push_back(box(0, inset, groove / 2.0, 0.0005, 0.0, pillar_height, slot, false));
  if (v.chance(0.7)) parts.push_back(box(0, -inset, groove / 2.0, 0.0005, 0.0, pillar_height, slot, false));
  return parts;
}

}  // namespace srf_simulator
