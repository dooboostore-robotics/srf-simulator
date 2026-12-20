#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 포스터 칸막이 (고정, 길이가 x): 칠벽 + 걸레받이 (10 cm) + 양면 포스터 (빨강 · 흰 바둑판). seed 로 가로 · 세로 포스터, 1 · 2 장, 틀 (없음 · 노란 · 검은), 걸레받이 색이 다르다. 포스터는 긴 끝 쪽에 붙는다
class PosterPartition final : public Solid {
 public:
  explicit PosterPartition(double length = 1.7, double wall_height = 0.5, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "poster_partition"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double wall_height, unsigned seed);
};

}  // namespace srf_simulator
