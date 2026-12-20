#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 사무실 칸막이: 판 (직물 · 나무 · 흰 멜라민, 1 장 또는 2 장) + 윗 테 (둥근 테 · 덮개 · 없음) + 기둥 · 발 (양끝 발 · 받침대 · 없음). seed 로 높이도 1.3 · 1.15 m 중 하나
class Partition final : public Solid {
 public:
  explicit Partition(double length = 1.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "partition"; }

 private:
  static std::vector<SolidPart> make_parts(double length, unsigned seed);
};

}  // namespace srf_simulator
