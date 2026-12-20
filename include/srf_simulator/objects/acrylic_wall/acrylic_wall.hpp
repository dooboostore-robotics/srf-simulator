#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 아크릴 벽판 (고정, 길이가 x): 약간 파란 회색 판에 빛이 비치는 광택 (실물 사진 acrylic_wall). 경기장 · 미로 벽 (분리수거 미로의 실측: 높이 30 cm).
//   판 여섯 면이 모두 닫혀 있고 (윗면 · 끝면 포함) 윗모서리는 빛을 더 받는 잘린 면
class AcrylicWall final : public Solid {
 public:
  explicit AcrylicWall(double length = 1.0, double wall_height = 0.30, double thickness = 0.012);
  [[nodiscard]] std::string kind() const override { return "acrylic_wall"; }

  static std::vector<SolidPart> make_parts(double length, double wall_height, double thickness);
};

}  // namespace srf_simulator
