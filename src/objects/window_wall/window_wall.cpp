#include "srf_simulator/objects/window_wall/window_wall.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <algorithm>
#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

WindowWall::WindowWall(double length, double level, unsigned seed) : Solid(worn(make_parts(length, level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::Edge;
}

// seed 로 정하는 것: 멀리언 간격 (1.0 · 1.4 · 2.0 m) · 가로 띠 (위 · 아래 여닫이 창 자리) · 바깥 창턱 · 블라인드 (롤 · 베네치안 · 커튼 없음 · 커튼)
std::vector<SolidPart> WindowWall::make_parts(double length, double level, unsigned seed) {
  Variation v(seed);
  const double pitch = std::array<double, 3>{1.0, 1.4, 2.0}[static_cast<std::size_t>(v.pick(3))];
  const bool transom = v.chance(0.5), sill = v.chance(0.5);
  const int blind = v.pick(4);  // 0 없음 · 1 롤 블라인드 · 2 베네치안 (고정 살) · 3 천 커튼 (양옆)
  const Surface brushed{"brushed_metal", 0.6, 0.7};
  const Color alu{0.82, 0.83, 0.85};
  std::vector<SolidPart> parts;
  parts.push_back(box(0, 0, length / 2.0, 0.015, 0.0, level, {0.72, 0.85, 0.97}).with({"plastic_1", 0.3, 1.0}).rough(roughness::kGlass));  // 유리 (강한 광택) — 바깥 낮 하늘빛으로 빛난다
  parts.back().emission = 0.7;
  for (double x = -length / 2.0; x <= length / 2.0 + 1e-6; x += pitch) parts.push_back(box(x, 0, 0.04, 0.05, 0.0, level, alu).with(brushed).metal());  // 멀리언
  parts.push_back(box(0, 0, length / 2.0, 0.05, 0.0, 0.08, alu).with(brushed).metal());
  parts.push_back(box(0, 0, length / 2.0, 0.05, level - 0.08, 0.08, alu, true, 0.0, true).with(brushed).metal());
  if (transom) {  // 가로 띠: 위 · 아래 여닫이 칸을 나눈다 (위쪽 칸은 조금 열린 듯 틈 테두리)
    const double z = level * 0.7;
    parts.push_back(box(0, 0, length / 2.0, 0.045, z, 0.05, alu).with(brushed).metal());
    SolidPart sash = box(0, 0.0, length / 2.0 - 0.02, 0.012, z + 0.05, 0.012, alu, false);
    sash.sensed = false;
    parts.push_back(sash.with(brushed).metal());
  }
  if (sill) {  // 바깥 창턱 (밖으로 나온 돌 · 콘크리트 띠)
    parts.push_back(box(0, 0.08, length / 2.0, 0.08, -0.02, 0.04, {0.85, 0.84, 0.82}).with({"concrete_1", 1.5, 0.1}));  // 바깥으로 0.16 m
  }
  if (blind == 1) {  // 롤 블라인드 (주황 천): 위 롤 통 · 내려온 천 · 아래 무게 막대. 칸마다 내린 길이가 다르다
    int pane = 0;
    for (double x = -length / 2.0 + pitch / 2.0; x < length / 2.0; x += pitch, ++pane) {
      const double drop = 0.6 + 0.9 * ((pane * 37) % 10) / 9.0;  // 0.6 ~ 1.5 m
      const double half = std::min(pitch / 2.0 - 0.07, length / 2.0 - std::abs(x));  // 끝 칸은 벽 끝을 넘지 않는다
      parts.push_back(box(x, -0.06, half, 0.025, level - 0.155, 0.05, {0.9, 0.9, 0.9}, false).with({"plastic_3", 0.2, 0.4}));  // 롤 통 (가로 막대)
      parts.push_back(box(x, -0.06, half, 0.003, level - 0.15 - drop, drop, {0.95, 0.5, 0.18}, false).with({"fabric_light", 0.25, 0.0}));
      parts.push_back(box(x, -0.06, half, 0.008, level - 0.17 - drop, 0.02, alu, false).with({"brushed_metal", 0.2, 0.6}).metal());
    }
  } else if (blind == 2) {  // 베네치안: 칸마다 얇은 살 (위쪽 절반이 내려와 있다)
    for (double x = -length / 2.0 + pitch / 2.0; x < length / 2.0; x += pitch) {
      for (double z = level - 0.15; z > level * 0.5; z -= 0.06) {
        SolidPart slat = box(x, -0.06, std::min(pitch / 2.0 - 0.04, length / 2.0 - std::abs(x)), 0.012, z - 0.012, 0.012, {0.93, 0.93, 0.9}, false);
        slat.sensed = false;
        parts.push_back(slat.with({"plastic_3", 0.2, 0.4}));
      }
    }
  } else if (blind == 3) {  // 천 커튼: 양 끝 기둥 쪽에 늘어진 천
    for (const double side : {-1.0, 1.0}) {
      SolidPart curtain = box(side * (length / 2.0 - 0.3), -0.12, 0.25, 0.02, 0.0, level - 0.1, {0.85, 0.8, 0.72}, false);
      curtain.sensed = false;
      parts.push_back(curtain.with({"fabric_light", 0.8, 0.0}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
