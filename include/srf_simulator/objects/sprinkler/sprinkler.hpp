#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장 스프링클러 헤드: 금속 받침 · 유리구 (빨간) · 디플렉터 (천장)
class Sprinkler final : public Solid {
 public:
  explicit Sprinkler(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "sprinkler"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
