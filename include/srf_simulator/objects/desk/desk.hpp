#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 책상 (흰 상판, 둥근 모서리) + 양끝 A자 철제 다리 + 위에 소품 (종이 · 컵 · 공책 · 작은 화분, seed 로 다르게)
class Desk final : public Solid {
 public:
  static constexpr double kTopHeight = 0.75;  // 바닥에서 상판 윗면까지 (m) — 위에 얹는 소품 (모니터 · 스탠드 · 노트북) 의 높이
  explicit Desk(double width = 2.0, double depth = 0.8, std::array<double, 3> top_color = {0.95, 0.95, 0.94}, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "desk"; }
  // 이 seed 의 책상에 붙은 서랍 보조대 자리: −1 왼쪽 (−x) · 0 없음 · 1 오른쪽 (+x). 책상 밑에 서랍장 (Pedestal) 을 따로 넣을 때 반대쪽에 둔다
  [[nodiscard]] static int drawer_side(unsigned seed);

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, std::array<double, 3> top_color, unsigned seed);
};

}  // namespace srf_simulator
