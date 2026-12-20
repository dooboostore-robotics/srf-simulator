#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 철제 서류 캐비닛: 몸통 + 앞 (+x) 서랍 (2 ~ 5 단, seed) 또는 문 두 짝 · 손잡이 · 받침 (걸레받이 · 바퀴) · 잠금 · 열린 서랍 (seed)
class Cabinet final : public Solid {
 public:
  explicit Cabinet(double width = 0.6, double depth = 1.0, double cabinet_height = 1.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "cabinet"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double cabinet_height, unsigned seed);
};

}  // namespace srf_simulator
