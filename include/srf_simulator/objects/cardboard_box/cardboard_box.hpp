#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 골판지 상자 (떠 있는 물체, 150 g — 밀면 밀리고 넘어진다). 실측 장애물 상자: 폭 205 (x) × 두께 70 (y) × 높이 205 mm.
//   큰 면 (±y) · 좁은 면 (±x) 은 실물 사진 한 장씩, 위아래는 무늬 없는 골판지. 여섯 면이 모두 닫혀 있다.
//   seed: 골판지 색 · 테이프 (위를 가로지르는 갈색 테이프 — 있고 없음 · 폭 · 내려온 길이) · 모서리 눌린 자국이 상자마다 다르다
class CardboardBox final : public Solid {
 public:
  static constexpr double kWidth = 0.205, kThickness = 0.07, kHeight = 0.205;

  // crushed: 밟히거나 눌려 찌그러진 상자 — 윗모서리 한 곳이 눌려 큰 면 · 좁은 면이 대각선으로 깊게 (1 ~ 2 cm) 접혀 들어갔다
  explicit CardboardBox(unsigned seed = 0, bool crushed = false, double width = kWidth, double thickness = kThickness, double box_height = kHeight);
  [[nodiscard]] std::string kind() const override { return "cardboard_box"; }

  static std::vector<SolidPart> make_parts(unsigned seed, bool crushed, double width, double thickness, double box_height);
};

}  // namespace srf_simulator
