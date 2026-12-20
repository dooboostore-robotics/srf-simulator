#include "srf_simulator/objects/crate/crate.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Crate::Crate(double side, double crate_height, unsigned seed) : Solid(worn(make_parts(side, crate_height, seed), seed, Wear::furniture()), 8.0) {}

std::vector<SolidPart> Crate::make_parts(double side, double crate_height, unsigned seed) {
  Variation v(seed);
  const double h = side / 2.0, height = crate_height;
  std::vector<SolidPart> parts;
  const int style = v.pick(3);  // 나무 살 상자 · 플라스틱 상자 (격자 턱 · 손잡이 구멍) · 나무 판 상자 (뚜껑)
  if (style == 0) {
    const Color pine = v.shade({0.88, 0.7, 0.48}, 0.08), dark = v.shade({0.62, 0.45, 0.28}, 0.08);
    parts.push_back(box(0, 0, h - 0.012, h - 0.012, 0.0, height, {0.55, 0.42, 0.28}).with({"wood", 0.5, 0.2}));  // 속 (충돌 · 보이지 않는 몸)
    const int planks = 2 + v.pick(3);  // 옆판 줄 수 (2 ~ 4)
    const double plank = height / planks;
    for (int i = 0; i < planks; ++i) {
      const double z = i * plank + 0.004;
      for (const double sign : {-1.0, 1.0}) {
        parts.push_back(box(sign * (h - 0.006), 0, 0.006, h - 0.02, z, plank - 0.008, pine, false).with({"wood", 0.45, 0.25}));
        parts.push_back(box(0, sign * (h - 0.006), h - 0.02, 0.006, z, plank - 0.008, pine, false).with({"wood", 0.45, 0.25}));
      }
    }
    if (v.chance(0.7)) {  // 모서리 기둥 (없는 것도 있다)
      for (const double sx : {-1.0, 1.0}) {
        for (const double sy : {-1.0, 1.0}) parts.push_back(box(sx * (h - 0.02), sy * (h - 0.02), 0.022, 0.022, 0.0, height, dark, false).with({"wood", 0.4, 0.2}));
      }
    }
  } else if (style == 1) {  // 플라스틱 상자: 얇은 벽 · 가로 턱 · 양옆 손잡이 구멍
    const Color colors[] = {{0.2, 0.42, 0.7}, {0.3, 0.6, 0.35}, {0.55, 0.56, 0.58}, {0.9, 0.7, 0.2}};
    const Color plastic = v.shade(colors[v.pick(4)], 0.05);
    const Color dark{0.12, 0.12, 0.13};
    const double t = 0.01;
    parts.push_back(box(0, 0, h, h, 0.0, 0.01, plastic).with({"plastic", 0.3, 0.4}));  // 바닥
    for (const double sign : {-1.0, 1.0}) {
      parts.push_back(box(sign * (h - t), 0, t, h, 0.0, height, plastic).with({"plastic", 0.3, 0.4}));
      parts.push_back(box(0, sign * (h - t), h - t, t, 0.0, height, plastic).with({"plastic", 0.3, 0.4}));
    }
    const int ribs = 2 + v.pick(2);  // 가로 턱 (벽 밖으로 조금 나온)
    for (int i = 1; i <= ribs; ++i) {
      const double z = height * i / (ribs + 1.0);
      for (const double sign : {-1.0, 1.0}) {
        parts.push_back(box(sign * (h + 0.002), 0, 0.002, h * 0.9, z, 0.012, plastic, false).with({"plastic", 0.3, 0.4}));
        parts.push_back(box(0, sign * (h + 0.002), h * 0.9, 0.002, z, 0.012, plastic, false).with({"plastic", 0.3, 0.4}));
      }
    }
    for (const double sign : {-1.0, 1.0}) {  // 손잡이 구멍 (벽에 낸 어두운 자리)
      parts.push_back(box(sign * (h + 0.0015), 0, 0.0015, h * 0.25, height * 0.7, height * 0.12, dark, false));
    }
  } else {  // 나무 판 상자: 막힌 옆판 · 뚜껑 판 (충돌)
    const Color pine = v.shade({0.82, 0.62, 0.42}, 0.08);
    const double wall = 0.012, lid = 0.02;
    for (const double sign : {-1.0, 1.0}) {
      parts.push_back(box(sign * (h - wall), 0, wall, h, 0.0, height - lid, pine).with({"wood", 0.5, 0.2}));
      parts.push_back(box(0, sign * (h - wall), h - wall, wall, 0.0, height - lid, pine).with({"wood", 0.5, 0.2}));
    }
    parts.push_back(box(0, 0, h, h, height - lid, lid, pine).with({"wood", 0.5, 0.2}));  // 뚜껑 판
  }
  return parts;
}

}  // namespace srf_simulator
