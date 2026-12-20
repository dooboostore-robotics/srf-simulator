#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 가로등 (고정): 기둥 (빨강 · 흰 줄무늬) + 받침 + 등 — 모양 4 가지 (seed): 팔 하나 (등 하나) · 팔 둘 (양쪽 등) · 꼭대기 초롱 (팔 없음) · 납작 LED 판 (긴 팔).
//   기둥 (과 받침) 은 부딪힌다, 팔 · 등은 그림만
class StreetLamp final : public Solid {
 public:
  explicit StreetLamp(double height = 1.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "street_lamp"; }

 private:
  static std::vector<SolidPart> make_parts(double height, unsigned seed);
};

}  // namespace srf_simulator
