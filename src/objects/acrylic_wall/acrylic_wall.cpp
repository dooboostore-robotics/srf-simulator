#include "srf_simulator/objects/acrylic_wall/acrylic_wall.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <algorithm>

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

AcrylicWall::AcrylicWall(double length, double wall_height, double thickness, unsigned seed) : Solid(worn(make_parts(length, wall_height, thickness, seed), seed, Wear::acrylic()), 0.0) {
  contact_shadow_ = ContactShadow::None;  // 카펫 위 얇은 판: 분리수거 미로처럼 그림자 띠 없이
}

std::vector<SolidPart> AcrylicWall::make_parts(double length, double wall_height, double thickness, unsigned seed) {
  Variation v(seed);
  // 옆면: 그림 한 장이 판 높이의 두 배를 덮는다 (흐린 사진이라 이음매가 덜 보이게) — 높은 광택 (아크릴)
  const double edge = std::min(0.002, thickness / 4.0);
  const Color tint = v.shade({1.0, 1.0, 1.0}, 0.03);
  std::vector<SolidPart> parts{box(0, 0, length / 2.0, thickness / 2.0, 0.0, wall_height - edge, tint).with({"acrylic_wall", 2.0 * wall_height, 1.6}).rough(roughness::kGlass),
                               // 윗면 (잘린 단면): 판과 같은 파란 회색에 반사는 약하게 — 두꺼운 벽의 넓은 윗면이 천장 빛에 하얗게 날지 않게
                               box(0, 0, length / 2.0, thickness / 2.0, wall_height - edge, edge, {0.40 * tint[0], 0.41 * tint[1], 0.46 * tint[2]}).with({"plastic_1", 0.05, 0.3})};
  // 모서리 이 빠짐 (운반 중 부딪힌 자리): 윗모서리에 0 ~ 2 개, 흰 깨진 면이 보인다 — 겉모양만
  for (int i = 0, n = v.pick(3); i < n; ++i) {
    SolidPart chip = box((v.chance(0.5) ? 1.0 : -1.0) * (length / 2.0 - 0.004), 0.0, 0.004, thickness / 2.0 + 0.0003, wall_height - 0.012, 0.012, {0.93, 0.94, 0.96}, false).rough(roughness::kPaint);
    chip.sensed = false;
    parts.push_back(chip);
  }
  return parts;
}

}  // namespace srf_simulator
