#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 사무실 칸막이: 직물 판 + 알루미늄 둥근 테 (위 캡슐 · 양옆 기둥) + 받침 발
class Partition final : public Solid {
 public:
  explicit Partition(double length = 1.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "partition"; }

 private:
  static std::vector<SolidPart> make_parts(double length);
};

}  // namespace srf_simulator
