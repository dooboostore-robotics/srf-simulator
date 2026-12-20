#pragma once
#include <string>

#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 살짝 물결치는 바닥 (화면에만 — 물리 바닥은 World 가 평평하게 가진다): 마루 · 타일 한 장 (texture) 을 ±2 cm 물결 위에 편다.
//   물결 = 0.012 sin(1.7x + 0.3) cos(1.3y) + 0.005 sin(4.1x + 2.3y) (중심 center_x · center_y 기준 월드 좌표 — 이웃 바닥과 이음새가 맞는다)
class WavyFloor final : public Solid {
 public:
  WavyFloor(double width, double depth, std::string texture, double texture_size, double center_x = 0.0, double center_y = 0.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "wavy_floor"; }
  // 물결 높이 (m) — 같은 식을 쓰는 것 (러그 · 언덕 · 장애물) 이 바닥과 맞추려고 부른다
  static double ripple(double x, double y);

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, const std::string& texture, double texture_size, double center_x, double center_y,
                                           unsigned seed);
};

}  // namespace srf_simulator
