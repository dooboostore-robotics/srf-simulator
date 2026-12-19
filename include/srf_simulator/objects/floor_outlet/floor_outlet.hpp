#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 바닥 콘센트 박스와 거기서 책상으로 가는 전선: 바닥에 박힌 금속 덮개 (가끔 뚜껑이 열리고 플러그가 꽂혀 있다) +
//   전선 2~3 가닥이 바닥을 구불구불 지나 (target_x, target_y) 의 책상 다리를 타고 desk_height 까지 올라간다. seed 로 색 · 구불거림 · 개수가 다르다
class FloorOutlet final : public Solid {
 public:
  explicit FloorOutlet(double target_x = 0.8, double target_y = 0.0, double desk_height = 0.75, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "floor_outlet"; }

 private:
  static std::vector<SolidPart> make_parts(double target_x, double target_y, double desk_height, unsigned seed);
};

}  // namespace srf_simulator
