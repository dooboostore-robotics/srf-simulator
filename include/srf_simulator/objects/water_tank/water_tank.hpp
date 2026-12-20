#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 옥상 물탱크 (고정): 몸통 모양 4 가지 (seed) — 둥근 통 (받침 다리 넷) · 높은 통 (사각 받침 · 사다리) · 공 (다리 셋) · 눕힌 통 (받침 둘).
//   둥근 통 · 높은 통은 바닥부터 원기둥 한 덩이로 막는다 (받침 밑으로 못 간다), 공 · 눕힌 통은 몸통 모양 그대로 부딪힌다.
//   radius = 몸통 반지름 (발자국), height = 높이 (눕힌 통은 길이 1.6 × height)
class WaterTank final : public Solid {
 public:
  explicit WaterTank(double radius = 0.5, double height = 1.2, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "water_tank"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double height, unsigned seed);
};

}  // namespace srf_simulator
