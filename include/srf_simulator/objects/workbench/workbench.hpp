#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 작업대: 두꺼운 나무 판 · 쇠 다리와 가로대 · 아래 선반 · 바이스 · 공구함. 폭이 y. seed 로 나무 · 칠 · 공구함 색 · 자리가 다르다
class Workbench final : public Solid {
 public:
  explicit Workbench(double depth = 0.7, double width = 1.4, double height = 0.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "workbench"; }

 private:
  static std::vector<SolidPart> make_parts(double depth, double width, double height, unsigned seed);
};

}  // namespace srf_simulator
