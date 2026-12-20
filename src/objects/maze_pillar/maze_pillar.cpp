#include "srf_simulator/objects/maze_pillar/maze_pillar.hpp"

namespace srf_simulator {

MazePillar::MazePillar(Kind kind, double size, double pillar_height) : Solid(make_parts(kind, size, pillar_height), 0.0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> MazePillar::make_parts(Kind kind, double size, double pillar_height) {
  const double h = size / 2.0;
  if (kind == Kind::Connector) return {box(0, 0, h, h, 0.0, pillar_height, {0.08, 0.22, 0.92}).with({"plastic_1", 0.05, 0.7})};
  std::vector<SolidPart> parts{box(0, 0, h, h, 0.0, pillar_height, {0.78, 0.80, 0.83}).with({"brushed_metal", 0.1, 1.2})};
  const double groove = size * 0.2, inset = h + 0.0005;  // 홈: 폭 = 한 변의 1/5, 면에서 살짝 밖에 어두운 띠로
  const Color slot{0.30, 0.31, 0.33};
  parts.push_back(box(inset, 0, 0.0005, groove / 2.0, 0.0, pillar_height, slot, false));
  parts.push_back(box(-inset, 0, 0.0005, groove / 2.0, 0.0, pillar_height, slot, false));
  parts.push_back(box(0, inset, groove / 2.0, 0.0005, 0.0, pillar_height, slot, false));
  parts.push_back(box(0, -inset, groove / 2.0, 0.0005, 0.0, pillar_height, slot, false));
  return parts;
}

}  // namespace srf_simulator
