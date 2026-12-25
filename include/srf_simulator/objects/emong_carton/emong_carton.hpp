#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 남양 에몽 190ml 우유팩 (초코에몽 · 말차에몽, 떠 있는 물체). 실측 (초코에몽): 몸통 110 mm + 윗면 3 mm, 가로 50 mm (y), 세로 37 mm (x).
//   윗면 (제품 사진): 맛 색 판 위로 봉합 핀 (폭 5 mm) 이 가로 (y) 로 길게 눕혀 접혀 있고 (두께 1.5 mm), 한쪽 끝 가까이 흰 빨대 구멍 (지름 7 mm).
//   (예전 실측 118 mm 는 핀 5 mm 를 세운 높이였다 — 사진처럼 핀이 누우면 약 114.5 mm)
//   앞 (+x) · 뒤 (−x) = 앞면 사진, 오른쪽 (+y) · 왼쪽 (−y) = 옆면 사진 (뒷면 · 왼쪽 사진은 없어 같은 그림을 쓴다).
//   닫힌 모양: 네 옆면 + 밑면 (접어 붙인 종이) + 윗면 + 지붕 핀. crushed = 앞뒤로 눌려 얇아지고 낮아지며 앞 · 뒤 판이 비뚤어진다
class EmongCarton final : public Solid {
 public:
  enum class Flavor { Choco, Matcha };
  static constexpr double kWidth = 0.050, kDepth = 0.037, kBodyHeight = 0.110, kTop = 0.003, kFin = 0.0015;  // kFin: 눕혀 접힌 봉합 핀 두께

  explicit EmongCarton(Flavor flavor = Flavor::Choco, bool crushed = false, unsigned seed = 0, bool brand = true);  // brand = false: 상표 없는 우리 그림 셋 가운데 seed 가 고른다
  [[nodiscard]] std::string kind() const override { return "emong_carton"; }
  [[nodiscard]] SoftConfig soft_defaults() const override { return {680.0, 0.85, 0.002, {}}; }  // 어림: 캔과 병 사이

  // 찌그러진 치수: 세로 (x) · 몸통 높이 · 앞뒤 판 비틀림 (rad) — seed 로 정해진다
  struct Shape {
    double depth = kDepth, body = kBodyHeight, bend = 0.0;
  };
  static Shape shape(bool crushed, unsigned seed);
  static std::vector<SolidPart> make_parts(Flavor flavor, bool crushed, unsigned seed);
};

}  // namespace srf_simulator
