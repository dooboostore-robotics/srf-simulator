#include "srf_simulator/objects/ceiling_diffuser/ceiling_diffuser.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

CeilingDiffuser::CeilingDiffuser(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

// seed 마다 모양: 둥근 (고리 2 · 3 · 4 겹) · 정사각 살창 (격자 3 · 4 칸) · 긴 슬롯 (슬롯 2 · 3 줄)
std::vector<SolidPart> CeilingDiffuser::make_parts(double level, unsigned seed) {
  Variation v(seed);
  const int shape = v.pick(3);
  const Color white{0.93, 0.93, 0.94};
  const Surface paint{"plastic_3", 0.3, 0.3};  // 흰 분체 도장 금속
  const Color dark{0.22, 0.22, 0.24};            // 틈 안쪽 (그늘)
  std::vector<SolidPart> parts;
  if (shape == 0) {  // 둥근: 바깥 판 · 층층이 들어간 고리 · 가운데 판
    const int rings = 2 + v.pick(3);
    parts.push_back(cyl(0, 0, 0.30, level - 0.015, 0.015, white, false, true).with(paint));
    for (int i = 0; i < rings; ++i) {
      const double r = 0.27 - 0.09 * i / rings;
      parts.push_back(cyl(0, 0, r, level - 0.03 - 0.015 * i, 0.015, {0.88 - 0.02 * i, 0.88 - 0.02 * i, 0.9}, false, true).with(paint));
    }
  } else if (shape == 1) {  // 정사각 살창: 판 + 격자 살 (살 사이 틈은 그늘)
    const int cells = 3 + v.pick(2);
    parts.push_back(box(0, 0, 0.30, 0.30, level - 0.015, 0.015, white, false, 0.0, true).with(paint));
    for (int i = 0; i < cells; ++i) {
      const double t = -0.30 + 0.60 * (i + 0.5) / cells;
      parts.push_back(box(t, 0, 0.3 / cells * 0.35, 0.27, level - 0.035, 0.02, {0.9, 0.9, 0.92}, false, 0.0, true).with(paint));
      parts.push_back(box(0, t, 0.27, 0.3 / cells * 0.35, level - 0.035, 0.02, {0.9, 0.9, 0.92}, false, 0.0, true).with(paint));
    }
  } else {  // 긴 슬롯: 긴 판에 가로 틈 (그늘진 안쪽) 2 · 3 줄
    const int slots = 2 + v.pick(2);
    parts.push_back(box(0, 0, 0.30, 0.09, level - 0.015, 0.015, white, false, 0.0, true).with(paint));
    for (int i = 0; i < slots; ++i) {
      const double t = -0.07 + 0.14 * i / (slots - 1);
      parts.push_back(box(0, t, 0.24, 0.012, level - 0.03, 0.01, dark, false, 0.0, true));
    }
  }
  return parts;
}

}  // namespace srf_simulator
