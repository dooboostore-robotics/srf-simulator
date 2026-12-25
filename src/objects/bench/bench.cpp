#include "srf_simulator/objects/bench/bench.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Bench::Bench(double length, double depth, unsigned seed) : Solid(worn(make_parts(length, depth, seed), seed, Wear::furniture()), 25.0) {}

// seed 마다 고르는 구조: 판 2 ~ 5 장 (틈 있음) · 다리 (검은 철 틀 · 나무 측판 · 둥근 기둥 넷) · 등받이 있음 / 없음
std::vector<SolidPart> Bench::make_parts(double length, double depth, unsigned seed) {
  Variation v(seed);
  const Color iron{0.12, 0.12, 0.13}, wood{0.85, 0.65, 0.45};
  // 다리 · 등받이 · 판 수 조합을 seed % 12 로 돌려 8 seed 가 모두 다른 실루엣이 되게 한다
  const int combo = static_cast<int>(seed % 12);
  const int legs = combo % 3;
  const bool backrest = (combo / 3) % 2 == 1;
  const int slats = (combo / 6) % 2 == 0 ? 3 : 5;
  using namespace fittings;
  std::vector<SolidPart> parts;
  Pile screws, irons;
  const Surface paint{"plastic_1", 0.3, 0.4};
  const double pitch = depth / slats, half = pitch / 2.0 - 0.006;
  for (int i = 0; i < slats; ++i) {
    board(parts, box(0, -depth / 2.0 + pitch * (i + 0.5), length / 2.0, half, 0.41, 0.04, v.shade(wood, 0.05)).with({"wood_2", 0.6, 0.35}), 0.006);
    for (const double sx : {-1.0, 1.0}) screws.add(bolt(0.005), sx * (length / 2.0 - 0.12), -depth / 2.0 + pitch * (i + 0.5), 0.45);
  }
  for (const double sx : {-1.0, 1.0}) {
    const double x = sx * (length / 2.0 - 0.12);
    if (legs == 0) {  // 검은 철 틀: 발 두 개 + 가로대
      for (const double sy : {-1.0, 1.0}) board(parts, box(x, sy * (depth / 2.0 - 0.02), 0.02, 0.015, 0.0, 0.41, iron).with(paint), 0.004);
      board(parts, box(x, 0, 0.02, depth / 2.0, 0.37, 0.03, iron).with(paint), 0.004);
      for (const double sy : {-1.0, 1.0}) irons.add(bar({x, sy * (depth / 2.0 - 0.03), 0.22}, {x, sy * 0.01, 0.375}, 0.012, 0.004)).add(rounded_box(0.034, 0.022, 0.005, 0.002, 1), x, sy * (depth / 2.0 - 0.023), 0.005);
    } else if (legs == 1) {  // 나무 측판: 양끝을 막은 판
      board(parts, box(x, 0, 0.02, depth / 2.0 - 0.01, 0.0, 0.41, v.shade(wood, 0.08)).with({"wood_2", 0.6, 0.35}), 0.005);
    } else {  // 둥근 기둥 넷
      for (const double sy : {-1.0, 1.0}) {
        parts.push_back(hidden(cyl(x, sy * (depth / 2.0 - 0.03), 0.02, 0.0, 0.41, iron)));
        irons.add(lathe({{0.0, 0.0}, {0.026, 0.0}, {0.026, 0.012}, {0.02, 0.018}, {0.02, 0.395}, {0.029, 0.402}, {0.029, 0.41}, {0.0, 0.41}}, 18), x, sy * (depth / 2.0 - 0.03));
      }
      irons.add(tube({{x, -depth / 2.0 + 0.03, 0.14}, {x, depth / 2.0 - 0.03, 0.14}}, 0.009));
    }
    if (backrest) {  // 등받이 기둥 (뒤쪽 끝에서 위로)
      board(parts, box(x, depth / 2.0 - 0.02, 0.015, 0.015, 0.41, 0.36, iron).with(paint), 0.004);
      screws.add(bolt(0.005), x, depth / 2.0 - 0.0405, 0.63, 0.0, 0.0, 1.5707963267948966);
    }
  }
  if (backrest) {  // 등판: 기둥 사이 가로 판 (앉는 판 위 0.2 m)
    board(parts, box(0, depth / 2.0 - 0.02, length / 2.0 - 0.12, 0.02, 0.6, 0.06, wood).with({"wood_2", 0.6, 0.35}), 0.008);
  }
  parts.push_back(screws.part({0.62, 0.63, 0.65}, {"brushed_metal", 0.1, 0.7}).metal());
  if (legs != 1) parts.push_back(irons.part(iron, paint));
  return parts;
}

}  // namespace srf_simulator
