#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 옥상 물탱크 (고정): 둥근 플라스틱 통 (청록 · 둥근 뚜껑) 이 받침 다리 위에 — 몸은 바닥부터 원기둥 한 덩이로 막는다
class WaterTank final : public Solid {
 public:
  explicit WaterTank(double radius = 0.5, double height = 1.2, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "water_tank"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double height, unsigned seed);
};

}  // namespace srf_simulator
