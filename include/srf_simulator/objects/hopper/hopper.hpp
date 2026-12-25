#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 투입 호퍼: 다리 넷 위의 쇠 통, 위는 벌어진 깔때기, 앞 (+x) 아래로 물건이 나가는 입구. 통은 비어 있고 벽마다 부딪힌다. seed 로 칠 · 보강대 · 긁힌 자국이 다르다
class Hopper final : public Solid {
 public:
  explicit Hopper(double side = 1.2, double height = 2.1, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "hopper"; }

 private:
  static std::vector<SolidPart> make_parts(double side, double height, unsigned seed);
};

}  // namespace srf_simulator
