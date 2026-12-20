#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 풀 언덕 (고정): 둥근 언덕 (바닥에서 height, 밑 반지름 radius), 풀 그림. 바퀴로는 못 넘는다 — 몸은 언덕 모양에 맞춘 원기둥 (들).
//   모양 4 가지 (seed): 둥근 언덕 · 두 봉우리 · 길쭉한 언덕 (타원) · 둥근 언덕에 바위 · 덤불.
//   덤불 · 바위는 그림만 (부딪히지 않는다)
class GrassHill final : public Solid {
 public:
  explicit GrassHill(double radius = 0.3, double height = 0.12, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "grass_hill"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double height, unsigned seed);
};

}  // namespace srf_simulator
