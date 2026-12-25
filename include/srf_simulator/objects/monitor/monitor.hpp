#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 책상 위 모니터: 둥근 받침 · 휜 금속 목 · 둥근 모서리 얇은 베젤 · 화면. seed 로 조금 비뚤게 놓이고, 켜져 있으면 화면이 빛난다 (받침 · 목 · 몸통이 부딪힌다). 화면이 +x 쪽
class Monitor final : public Solid {
 public:
  explicit Monitor(double desk_height = 0.76, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "monitor"; }

 private:
  static std::vector<SolidPart> make_parts(double desk_height, unsigned seed);
};

}  // namespace srf_simulator
