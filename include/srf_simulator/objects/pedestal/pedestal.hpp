#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 바퀴 달린 3단 서랍 수납장 (둥근 모서리): seed 로 서랍 하나가 덜 닫혀 있거나, 흠집 · 색 바램이 다르다. 밀면 움직인다. 서랍 앞면이 +x
class Pedestal final : public Solid {
 public:
  explicit Pedestal(unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "pedestal"; }

 private:
  static std::vector<SolidPart> make_parts(unsigned seed);
};

}  // namespace srf_simulator
