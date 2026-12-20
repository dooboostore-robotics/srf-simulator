#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 나무 살 칸막이 (고정, 길이가 x): 10 cm 간격의 나무 살 + 위아래 가로대. 살 사이로 시야가 조금 빈다 (살은 광선에 맞고, 틈은 지나간다)
class SlatPartition final : public Solid {
 public:
  explicit SlatPartition(double length = 1.5, double wall_height = 0.5, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "slat_partition"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double wall_height, unsigned seed);
};

}  // namespace srf_simulator
