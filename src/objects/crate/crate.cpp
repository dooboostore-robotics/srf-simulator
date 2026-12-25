#include "srf_simulator/objects/crate/crate.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

namespace {
// 옆면 네 곳 (바깥이 ±x · ±y) 에 못 머리: 면을 따라 along, 높이 z, 가운데에서 면까지 out
void nail(fittings::Pile& pile, int face, double along, double z, double out) {
  const auto head = lathe({{0.0045, 0.0}, {0.0035, 0.0012}, {0.0, 0.0016}}, 8);
  const double sign = face % 2 == 0 ? 1.0 : -1.0;
  if (face < 2) pile.add(head, sign * out, along, z, 0.0, sign * 1.5707963);
  else pile.add(head, along, sign * out, z, 0.0, 0.0, -sign * 1.5707963);
}
}  // namespace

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
        fittings::board(parts, box(sign * (h - 0.006), 0, 0.006, h - 0.02, z, plank - 0.008, pine, false).with({"wood", 0.45, 0.25}));
        fittings::board(parts, box(0, sign * (h - 0.006), h - 0.02, 0.006, z, plank - 0.008, pine, false).with({"wood", 0.45, 0.25}));
      }
    }
    const bool posts = v.chance(0.7);  // 모서리 기둥 (없는 것도 있다)
    fittings::Pile nails;
    for (int i = 0; i < planks; ++i) {
      for (int face = 0; face < 4; ++face) {
        for (const double side : {-1.0, 1.0}) {
          for (const double up : {0.3, 0.7}) nail(nails, face, side * (h - (posts ? 0.022 : 0.035)), (i + up) * plank, posts ? h + 0.002 : h);
        }
      }
    }
    parts.push_back(nails.part({0.5, 0.5, 0.52}, {"brushed_metal", 0.1, 0.5}).metal());
    if (posts) {
      for (const double sx : {-1.0, 1.0}) {
        for (const double sy : {-1.0, 1.0}) fittings::board(parts, box(sx * (h - 0.02), sy * (h - 0.02), 0.022, 0.022, 0.0, height, dark, false).with({"wood", 0.4, 0.2}), 0.004);
      }
    }
  } else if (style == 1) {  // 플라스틱 상자: 얇은 벽 · 가로 턱 · 양옆 손잡이 구멍
    const Color colors[] = {{0.2, 0.42, 0.7}, {0.3, 0.6, 0.35}, {0.55, 0.56, 0.58}, {0.9, 0.7, 0.2}};
    const Color plastic = v.shade(colors[v.pick(4)], 0.05);
    const Color dark{0.12, 0.12, 0.13};
    const double t = 0.01;
    parts.push_back(box(0, 0, h, h, 0.0, 0.01, plastic).with({"plastic", 0.3, 0.4}));  // 바닥
    for (const double sign : {-1.0, 1.0}) {
      fittings::board(parts, box(sign * (h - t), 0, t, h, 0.0, height, plastic).with({"plastic", 0.3, 0.4}), 0.005);
      fittings::board(parts, box(0, sign * (h - t), h - t, t, 0.0, height, plastic).with({"plastic", 0.3, 0.4}), 0.005);
    }
    const int ribs = 2 + v.pick(2);  // 가로 턱 (벽 밖으로 조금 나온)
    for (int i = 1; i <= ribs; ++i) {
      const double z = height * i / (ribs + 1.0);
      for (const double sign : {-1.0, 1.0}) {
        fittings::board(parts, box(sign * (h + 0.002), 0, 0.002, h * 0.9, z, 0.012, plastic, false).with({"plastic", 0.3, 0.4}), 0.0015);
        fittings::board(parts, box(0, sign * (h + 0.002), h * 0.9, 0.002, z, 0.012, plastic, false).with({"plastic", 0.3, 0.4}), 0.0015);
      }
    }
    fittings::Pile shell;  // 윗 테 · 세로 살 · 손잡이 구멍의 테
    for (const double sign : {-1.0, 1.0}) {
      shell.add(rounded_box(0.004, h + 0.004, 0.009, 0.002, 1), sign * (h + 0.001), 0, height - 0.009).add(rounded_box(h, 0.004, 0.009, 0.002, 1), 0, sign * (h + 0.001), height - 0.009);
      for (int i = -2; i <= 2; ++i) {
        const double at = 0.42 * h * i;
        if (std::abs(i) == 2) shell.add(rounded_box(0.002, 0.004, 0.46 * height, 0.001, 1), sign * (h + 0.002), at, 0.48 * height);
        shell.add(rounded_box(0.004, 0.002, 0.46 * height, 0.001, 1), at, sign * (h + 0.002), 0.48 * height);
      }
      for (const double end : {-1.0, 1.0}) {
        shell.add(rounded_box(0.004, h * 0.25 + 0.006, 0.004, 0.002, 1), sign * (h + 0.002), 0, height * (0.76 + 0.06 * end) + 0.003 * end);
        shell.add(rounded_box(0.004, 0.004, height * 0.06 + 0.006, 0.002, 1), sign * (h + 0.002), end * (h * 0.25 + 0.003), height * 0.76);
      }
    }
    parts.push_back(shell.part(plastic, {"plastic", 0.3, 0.4}));
    for (const double sign : {-1.0, 1.0}) {  // 손잡이 구멍 (벽에 낸 어두운 자리)
      parts.push_back(box(sign * (h + 0.0015), 0, 0.0015, h * 0.25, height * 0.7, height * 0.12, dark, false));
    }
  } else {  // 나무 판 상자: 막힌 옆판 · 뚜껑 판 (충돌)
    const Color pine = v.shade({0.82, 0.62, 0.42}, 0.08);
    const double wall = 0.012, lid = 0.02;
    fittings::Pile planks, battens, nails;  // 보이는 것: 옆판 세 장씩 · 모서리 띠 · 뚜껑 널 넷 · 못
    const double tall = height - lid, third = tall / 3.0;
    for (const double sign : {-1.0, 1.0}) {
      parts.push_back(hidden(box(sign * (h - wall), 0, wall, h, 0.0, tall, pine)));
      parts.push_back(hidden(box(0, sign * (h - wall), h - wall, wall, 0.0, tall, pine)));
      for (int i = 0; i < 3; ++i) {
        planks.add(rounded_box(0.008, h - 0.004, third / 2.0 - 0.0015, 0.002, 1), sign * (h - 0.012), 0, (i + 0.5) * third);
        planks.add(rounded_box(h - 0.004, 0.008, third / 2.0 - 0.0015, 0.002, 1), 0, sign * (h - 0.012), (i + 0.5) * third);
      }
      for (const double end : {-1.0, 1.0}) {
        battens.add(rounded_box(0.004, 0.025, tall / 2.0, 0.002, 1), sign * (h - 0.003), end * (h - 0.025), tall / 2.0);
        battens.add(rounded_box(0.025, 0.004, tall / 2.0, 0.002, 1), end * (h - 0.025), sign * (h - 0.003), tall / 2.0);
      }
    }
    for (int face = 0; face < 4; ++face) {
      for (int i = 0; i < 6; ++i) nail(nails, face, (i % 2 == 0 ? 1.0 : -1.0) * (h - 0.025), (i / 2 + 0.5) * third, h + 0.001);
    }
    parts.push_back(hidden(box(0, 0, h, h, tall, lid, pine)));  // 뚜껑 판
    for (int i = 0; i < 4; ++i) {
      const double x = h * (0.5 * i - 0.75);
      planks.add(rounded_box(h / 4.0 - 0.0015, h, lid / 2.0, 0.002, 1), x, 0, tall + lid / 2.0);
      for (const double end : {-1.0, 1.0}) nails.add(lathe({{0.0045, 0.0}, {0.0035, 0.0012}, {0.0, 0.0016}}, 8), x, end * (h - 0.02), height);
    }
    parts.push_back(planks.part(pine, {"wood", 0.5, 0.2}));
    parts.push_back(battens.part({pine[0] * 0.88, pine[1] * 0.88, pine[2] * 0.88}, {"wood", 0.4, 0.2}));
    parts.push_back(nails.part({0.5, 0.5, 0.52}, {"brushed_metal", 0.1, 0.5}).metal());
  }
  return parts;
}

}  // namespace srf_simulator
