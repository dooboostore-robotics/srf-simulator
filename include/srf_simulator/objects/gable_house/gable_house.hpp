#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 박공지붕 집 (고정): 칠한 벽 (seed 로 색 · 칠 벗겨짐) + 걸레받이 + 창 둘 (흰 틀 · 파란 유리) + 현관 문 + 기와 지붕 (처마 10 cm).
//   벽 (상자) 과 지붕 아래 빈 자리 (지붕 상자) 가 부딪힌다. 앞 (−y) 에 문, 높이는 wall_height 까지 벽 · rise 만큼 마루
class GableHouse final : public Solid {
 public:
  explicit GableHouse(double width = 2.0, double depth = 1.6, double wall_height = 1.2, double rise = 0.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "gable_house"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double wall_height, double rise, unsigned seed);
};

}  // namespace srf_simulator
