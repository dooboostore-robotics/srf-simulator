#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 마루 손상 자리: 들뜬 · 빠진 마루 조각, 드러난 밑바닥, 깨진 조각, 긁힌 자국 (seed 로 크기 · 모양이 다르다). 위를 지나가도 부딪히지 않는다
class FloorDamage final : public Solid {
 public:
  explicit FloorDamage(double size = 0.8, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "floor_damage"; }

 private:
  static std::vector<SolidPart> make_parts(double size, unsigned seed);
};

}  // namespace srf_simulator
