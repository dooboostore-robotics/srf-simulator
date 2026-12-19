#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 바닥에 떨어진 쓰레기 한 무더기 (반지름 spread 안에 흩어짐): 구겨진 종이 · 찌그러진 캔 · 병뚜껑 · 구겨진 포장지 · 쓰러진 종이컵. seed 로 개수 · 종류 · 자리 · 색이 다르다 (부딪히지 않음)
class Litter final : public Solid {
 public:
  explicit Litter(double spread = 0.8, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "litter"; }

 private:
  static std::vector<SolidPart> make_parts(double spread, unsigned seed);
};

}  // namespace srf_simulator
