#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 벽화 벽 (길이가 x): 칠벽 위에 seed 로 마감이 다르다 (아래 나무 판벽 · 전면 나무 판 · 색 블록 3 장 · 벽화 그림 한 장), 판 이음 · 위 몰딩 유무
class MuralWall final : public Solid {
 public:
  explicit MuralWall(double length = 8.0, double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "mural_wall"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double level, unsigned seed);
};

}  // namespace srf_simulator
