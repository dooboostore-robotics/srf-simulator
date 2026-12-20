#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 토분 화분: 몸통 · 테두리 · 흙 + 잎 덩어리 셋 (밀면 움직인다)
class Planter final : public Solid {
 public:
  explicit Planter(double planter_radius = 0.2, double planter_height = 0.5, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "planter"; }

 private:
  static std::vector<SolidPart> make_parts(double planter_radius, double planter_height);
};

}  // namespace srf_simulator
