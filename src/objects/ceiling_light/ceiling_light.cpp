#include "srf_simulator/objects/ceiling_light/ceiling_light.hpp"

#include <array>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

CeilingLight::CeilingLight(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
  emit_light(0, 0, level - 0.25, {1.0, 0.96, 0.88}, 5.0, 8.0);  // 따뜻한 흰빛
}

// seed 마다 모양: 사각 판 (렌즈 살 3 · 5 줄 · 없음) · 긴 판 (직사각형) · 둥근 판 · 둥근 다운라이트 (천장에 묻힌 작은 구멍)
std::vector<SolidPart> CeilingLight::make_parts(double level, unsigned seed) {
  Variation v(seed);
  const int shape = v.pick(4);
  const Color aluminum{0.75, 0.76, 0.78};
  const Surface brushed{"brushed_metal", 0.3, 0.6};
  const Color glow{1.0, 0.98, 0.93};
  std::vector<SolidPart> parts;
  const auto panel = [&](SolidPart part) {
    part.emission = 1.0;  // 빛나는 확산판
    return part;
  };
  if (shape == 0 || shape == 1) {  // 사각 (정사각 · 긴 직사각) 판
    const double hy = shape == 0 ? 0.33 : 0.12;
    parts.push_back(box(0, 0, 0.33, hy, level - 0.02, 0.02, aluminum, false, 0.0, true).with(brushed).metal());
    parts.push_back(panel(box(0, 0, 0.30, hy - 0.03, level - 0.025, 0.006, glow, false, 0.0, true)));
    if (shape == 0) {  // 프리즘 렌즈: 살 (가로 세로 격자) 3 또는 5 줄
      const int bars = v.chance(0.5) ? 3 : 5;
      for (int i = 1; i < bars; ++i) {
        const double t = -0.30 + 0.60 * i / bars;
        parts.push_back(box(t, 0, 0.0035, 0.30, level - 0.03, 0.004, {0.9, 0.9, 0.9}, false, 0.0, true));
        parts.push_back(box(0, t, 0.30, 0.0035, level - 0.03, 0.004, {0.9, 0.9, 0.9}, false, 0.0, true));
      }
    }
  } else if (shape == 2) {  // 둥근 판: 금속 테 + 빛나는 원판
    parts.push_back(cyl(0, 0, 0.33, level - 0.02, 0.02, aluminum, false, true).with(brushed).metal());
    parts.push_back(panel(cyl(0, 0, 0.30, level - 0.025, 0.006, glow, false, true)));
  } else {  // 둥근 다운라이트: 흰 테 + 작은 빛나는 구멍, 그 위로 어두운 속통
    parts.push_back(cyl(0, 0, 0.12, level - 0.02, 0.02, {0.95, 0.95, 0.95}, false, true));
    parts.push_back(cyl(0, 0, 0.10, level - 0.08, 0.06, {0.2, 0.2, 0.22}, false, true));
    parts.push_back(panel(cyl(0, 0, 0.09, level - 0.085, 0.005, glow, false, true)));
  }
  return parts;
}

}  // namespace srf_simulator
