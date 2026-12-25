#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 팔레트에 쌓아 끈으로 묶은 골판지 상자 더미 (3 × 2 줄, 단은 levels). 상자마다 색 · 어긋남 · 테이프가 다르고 맨 위는 seed 에 따라 비어 있다. 한 덩어리로 움직인다
class BoxStack final : public Solid {
 public:
  explicit BoxStack(double length = 1.08, double width = 0.96, double box_height = 0.31, int levels = 2, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "box_stack"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double width, double box_height, int levels, unsigned seed);
};

}  // namespace srf_simulator
