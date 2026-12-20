#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 가로등 (고정): 빨강 · 흰 줄무늬 기둥 + 받침 + 팔 + 등 (흰 빛나는 갓). 기둥은 부딪힌다, 팔 · 등은 그림만
class StreetLamp final : public Solid {
 public:
  explicit StreetLamp(double height = 1.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "street_lamp"; }

 private:
  static std::vector<SolidPart> make_parts(double height, unsigned seed);
};

}  // namespace srf_simulator
