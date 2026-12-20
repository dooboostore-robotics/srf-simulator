#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 나무 카페 의자: 앉는 판 · 다리 넷 (검은 철) · 등받이 기둥 둘 + 등판 (−x 쪽). 밀면 움직인다
class Chair final : public Solid {
 public:
  explicit Chair(double chair_radius = 0.18, double seat_height = 0.45, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "chair"; }

 private:
  static std::vector<SolidPart> make_parts(double chair_radius, double seat_height);
};

}  // namespace srf_simulator
