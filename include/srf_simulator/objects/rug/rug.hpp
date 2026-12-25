#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 러그 (바닥에 깔린 천, 화면에만): 남색 테두리 · 베이지 · 빨강 고리 무늬 한 장 (rug.png) 이 판 전체에 한 번. 물결치는 바닥 위에 엎드린다 (WavyFloor::ripple).
//   center_x · center_y = 러그 가운데 (월드 좌표 — 바닥 물결과 맞춘다), 두께 4 mm. wavy 가 아니면 평평하다
class Rug final : public Solid {
 public:
  explicit Rug(double length = 1.0, double width = 0.7, double center_x = 0.0, double center_y = 0.0, unsigned seed = 0, bool wavy = true);
  [[nodiscard]] std::string kind() const override { return "rug"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double width, double center_x, double center_y, unsigned seed, bool wavy);
};

}  // namespace srf_simulator
