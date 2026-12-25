#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 포켓몬 몬스터볼 소다맛 220ml 투명 PET (떠 있는 물체). 실측: 높이 (뚜껑 포함) 170 mm, 몸통 5각 기둥 (외접원 지름 52.8 mm), 뚜껑 지름 23 mm.
//   몸통 = 제품 사진 한 바퀴 (라벨은 불투명, 라벨 없는 곳은 투명 — 그림의 알파). bare = 라벨을 뜯은 빈 병 그림.
//   닫힌 모양: 5각 바닥 (가운데가 들어간 발) · 5각 어깨가 목으로 · 목 · 흰 고리 · 빨간 스포츠 뚜껑 (윗면까지).
//   fill = 안에 든 음료 (0 빔 ~ 1 몸통 가득, 서 있을 때의 수면)
class PokemonSodaBottle final : public Solid {
 public:
  static constexpr double kDiameter = 0.0528, kHeight = 0.170;

  explicit PokemonSodaBottle(bool bare = false, bool crushed = false, double fill = 0.0, unsigned seed = 0, bool brand = true);  // brand = false: 상표 없는 우리 그림 셋 가운데 seed 가 고른다
  [[nodiscard]] std::string kind() const override { return "pokemon_soda_bottle"; }
  [[nodiscard]] SoftConfig soft_defaults() const override { return {700.0 + 1400.0 * fill_, 0.85, 0.008, {}}; }  // 어림: 빈 병은 잘 눌리고, 음료가 차면 단단하다

  static std::vector<SolidPart> make_parts(bool bare, bool crushed, double fill, unsigned seed);
  // 몸통 (음료가 차는 곳): 바닥 위 kBase ~ kBodyTop
  static constexpr double kBase = 0.010, kBodyTop = 0.114;

 private:
  double fill_;
};

}  // namespace srf_simulator
