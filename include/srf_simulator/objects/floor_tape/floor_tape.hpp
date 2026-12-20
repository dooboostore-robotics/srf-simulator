#pragma once
// 바닥 테이프 띠 (눈에만 보인다): 사각형 (0,0) ~ (width, depth) 의 둘레를 따라 붙인 올리브색 띠 4 개 (폭 strip, 두께 0.8 mm, 바닥에서 1 mm 위).
//   물체 원점은 사각형 가운데가 아니라 (0,0) 모서리 기준 (pose 는 그대로 쓴다). seed 마다 색이 조금 다르다 (바랜 정도).
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

class FloorTape final : public Solid {
 public:
  // style: -1 = seed 가 고른다 · 0 = 끊이지 않는 띠 · 1 = 토막 띠 · 2 = 빗금 (월드가 한 모양으로 고정할 때 쓴다)
  // style: -1 = seed 가 고른다 · 0 = 끊이지 않는 띠 · 1 = 토막 띠 · 2 = 빗금 · lines: -1 = seed · 1 = 한 줄 · 2 = 두 줄 (월드가 한 모양으로 고정할 때 쓴다)
  explicit FloorTape(double width = 2.4, double depth = 2.0, unsigned seed = 0, double strip = 0.012, int style = -1, int lines = -1);
  [[nodiscard]] std::string kind() const override { return "floor_tape"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, unsigned seed, double strip, int style, int lines);
};

}  // namespace srf_simulator
