#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 아크릴 벽판 (고정, 길이가 x): 약간 파란 회색 판에 빛이 비치는 광택 (실물 사진 acrylic_wall). 경기장 · 미로 벽 (분리수거 미로의 실측: 높이 30 cm).
//   판 여섯 면이 모두 닫혀 있고 (윗면 · 끝면 포함) 윗면은 잘린 단면. seed: 판 색 (조금 더 파랗거나 회색) · 같은 판 그림 위의 옅은 손자국 · 먼지 얼룩 (Wear::acrylic)
class AcrylicWall final : public Solid {
 public:
  explicit AcrylicWall(double length = 1.0, double wall_height = 0.30, double thickness = 0.012, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "acrylic_wall"; }

  static std::vector<SolidPart> make_parts(double length, double wall_height, double thickness, unsigned seed);
};

}  // namespace srf_simulator
