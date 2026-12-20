#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 코카-콜라 250ml 캔 (빈 캔, 떠 있는 물체 — 집고 밀 수 있다). 실측: 지름 52.5 mm, 높이 133 mm (찌그러진 것 110 mm).
//   몸통 = 실제 제품 사진을 한 바퀴 편 그림 (coca_cola_250ml_wrap), 위아래 알루미늄 테 약 4 mm.
//   닫힌 모양: 바닥은 오목한 돔 + 서는 테, 위는 어깨 · 입술 테 · 홈 · 뚜껑 판 · 따개
class CocaColaCan final : public Solid {
 public:
  static constexpr double kDiameter = 0.0525, kHeight = 0.133, kCrushedHeight = 0.110;

  explicit CocaColaCan(bool crushed = false, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "coca_cola_can"; }

  static std::vector<SolidPart> make_parts(bool crushed, unsigned seed);
};

}  // namespace srf_simulator
