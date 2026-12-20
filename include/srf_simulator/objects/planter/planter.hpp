#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 화분: 모양 · 재질 · 흙 + 식물 (잎 덩어리 · 줄기 · 다육 · 덤불) 을 seed 로 고른다 (밀면 움직인다)
class Planter final : public Solid {
 public:
  explicit Planter(double planter_radius = 0.2, double planter_height = 0.5, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "planter"; }

 private:
  static std::vector<SolidPart> make_parts(double planter_radius, double planter_height, unsigned seed);
};

}  // namespace srf_simulator
