#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 검은 관절형 책상 스탠드: 둥근 받침 · 아래팔 · 관절 · 위팔 · 갓 (seed 로 팔 각도 · 방향이 다르고, 켜져 있으면 갓 아래로 빛을 낸다). 받침 · 팔 · 갓이 부딪힌다
class DeskLamp final : public Solid {
 public:
  explicit DeskLamp(double desk_height = 0.76, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "desk_lamp"; }

 private:
  static std::vector<SolidPart> make_parts(double desk_height, unsigned seed);
};

}  // namespace srf_simulator
