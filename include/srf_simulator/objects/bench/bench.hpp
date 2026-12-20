#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 긴 나무 벤치: 나무 판 셋 + 양끝 검은 철제 다리 틀
class Bench final : public Solid {
 public:
  explicit Bench(double length = 1.6, double depth = 0.24, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "bench"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double depth);
};

}  // namespace srf_simulator
