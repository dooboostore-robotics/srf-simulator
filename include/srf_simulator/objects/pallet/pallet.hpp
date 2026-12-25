#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 나무 팔레트 (T-11: 1100 × 1100 × 150 mm): 윗널 일곱 · 받침목 셋 · 밑널 셋. 포크가 x 방향으로 들어가는 두 칸은 비어 있다. seed 로 나뭇결 · 바랜 색 · 널의 틀어짐 · 이 빠진 곳이 다르다
class Pallet final : public Solid {
 public:
  explicit Pallet(double length = 1.1, double width = 1.1, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "pallet"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double width, unsigned seed);
};

}  // namespace srf_simulator
