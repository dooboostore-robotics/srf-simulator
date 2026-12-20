#include "srf_simulator/objects/acrylic_wall/acrylic_wall.hpp"

#include <algorithm>

namespace srf_simulator {

AcrylicWall::AcrylicWall(double length, double wall_height, double thickness) : Solid(make_parts(length, wall_height, thickness), 0.0) {
  contact_shadow_ = ContactShadow::None;  // 카펫 위 얇은 판: 분리수거 미로처럼 그림자 띠 없이
}

std::vector<SolidPart> AcrylicWall::make_parts(double length, double wall_height, double thickness) {
  // 옆면: 그림 한 장이 판 높이의 두 배를 덮는다 (흐린 사진이라 이음매가 덜 보이게) — 높은 광택 (아크릴)
  const double edge = std::min(0.002, thickness / 4.0);
  return {box(0, 0, length / 2.0, thickness / 2.0, 0.0, wall_height - edge, {1.0, 1.0, 1.0}).with({"acrylic_wall", 2.0 * wall_height, 1.6}),
          // 윗면 (잘린 단면): 판과 같은 파란 회색에 반사는 약하게 — 두꺼운 벽 (지도에서 만든 경기장 벽) 의 넓은 윗면이 천장 빛에 하얗게 날지 않게
          box(0, 0, length / 2.0, thickness / 2.0, wall_height - edge, edge, {0.40, 0.41, 0.46}).with({"plastic_1", 0.05, 0.3})};
}

}  // namespace srf_simulator
