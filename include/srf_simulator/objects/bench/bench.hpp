#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 긴 나무 벤치: 나무 판 (2 ~ 5 장, seed) + 다리 (검은 철 틀 · 나무 측판 · 둥근 기둥, seed) + 등받이 (있거나 없거나)
class Bench final : public Solid {
 public:
  explicit Bench(double length = 1.6, double depth = 0.24, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "bench"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double depth, unsigned seed);
};

}  // namespace srf_simulator
