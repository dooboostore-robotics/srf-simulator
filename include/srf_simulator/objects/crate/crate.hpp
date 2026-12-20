#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 나무 상자: 판자 짠 옆면 · 모서리 기둥 넷 · 윗판 (밀면 움직인다)
class Crate final : public Solid {
 public:
  explicit Crate(double side = 0.45, double crate_height = 0.4, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "crate"; }

 private:
  static std::vector<SolidPart> make_parts(double side, double crate_height, unsigned seed);
};

}  // namespace srf_simulator
