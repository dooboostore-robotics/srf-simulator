#pragma once
// 카펫 바닥 (눈에만 보인다: 물리의 바닥은 World 가 이미 가진다). 실제 카펫 사진 (carpet_floor, 타일 한 장 0.6 m) 을 깐다.
//   굴곡: 40 ~ 100 cm 물결 셋 (±3 mm) + 4 cm 칸마다 카펫 결 (±1.5 mm). 물리 바닥은 평평하다 (털은 눌린다).
//   seed 마다 물결 방향 · 결이 다르다. 가운데 (원점) 기준으로 width (x) · depth (y) 만큼 깐다.
#include <vector>

#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

class CarpetFloor final : public Solid {
 public:
  // pattern: -1 = seed 가 고른다 (무늬 없음 · 세로 띠 · 격자 · 타일 이음매) · 0 ~ 3 = 그 무늬로 고정 (실기 녹화와 맞춘 월드는 0 으로 고정)
  explicit CarpetFloor(double width = 4.4, double depth = 4.0, unsigned seed = 0, int pattern = -1);
  [[nodiscard]] std::string kind() const override { return "carpet_floor"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, unsigned seed, int pattern);
};

}  // namespace srf_simulator
