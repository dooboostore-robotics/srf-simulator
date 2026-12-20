#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 풀 언덕 (고정): 가우스 모양의 둥근 언덕 (바닥에서 height, 밑 반지름 radius), 풀 그림. 바퀴로는 못 넘는다 — 가운데 원기둥 (지금 높이) 이 부딪힌다
class GrassHill final : public Solid {
 public:
  explicit GrassHill(double radius = 0.3, double height = 0.12, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "grass_hill"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double height, unsigned seed);
};

}  // namespace srf_simulator
