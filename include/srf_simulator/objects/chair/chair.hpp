#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 나무 카페 의자: 앉는 판 (사각 · 둥근, seed) · 다리 (네 다리 · 기둥 받침 · 고리, seed) · 등받이 기둥 + 등판 (판 · 가로살, seed) · 팔걸이 (seed). 등판은 −x 쪽. 밀면 움직인다
class Chair final : public Solid {
 public:
  explicit Chair(double chair_radius = 0.18, double seat_height = 0.45, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "chair"; }

 private:
  static std::vector<SolidPart> make_parts(double chair_radius, double seat_height, unsigned seed);
};

}  // namespace srf_simulator
