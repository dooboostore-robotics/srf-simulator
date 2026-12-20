#include "srf_simulator/objects/bench/bench.hpp"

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
  std::vector<SolidPart> parts;
  const double pitch = depth / slats, half = pitch / 2.0 - 0.006;
  for (int i = 0; i < slats; ++i) {
    parts.push_back(box(0, -depth / 2.0 + pitch * (i + 0.5), length / 2.0, half, 0.41, 0.04, v.shade(wood, 0.05)).with({"wood_2", 0.6, 0.35}));
  }
  for (const double sx : {-1.0, 1.0}) {
    const double x = sx * (length / 2.0 - 0.12);
    if (legs == 0) {  // 검은 철 틀: 발 두 개 + 가로대
      for (const double sy : {-1.0, 1.0}) parts.push_back(box(x, sy * (depth / 2.0 - 0.02), 0.02, 0.015, 0.0, 0.41, iron).with({"plastic_1", 0.3, 0.4}));
      parts.push_back(box(x, 0, 0.02, depth / 2.0, 0.37, 0.03, iron).with({"plastic_1", 0.3, 0.4}));
    } else if (legs == 1) {  // 나무 측판: 양끝을 막은 판
      parts.push_back(box(x, 0, 0.02, depth / 2.0 - 0.01, 0.0, 0.41, v.shade(wood, 0.08)).with({"wood_2", 0.6, 0.35}));
    } else {  // 둥근 기둥 넷
      for (const double sy : {-1.0, 1.0}) parts.push_back(cyl(x, sy * (depth / 2.0 - 0.03), 0.02, 0.0, 0.41, iron).with({"plastic_1", 0.3, 0.5}));
    }
    if (backrest) {  // 등받이 기둥 (뒤쪽 끝에서 위로)
      parts.push_back(box(x, depth / 2.0 - 0.02, 0.015, 0.015, 0.41, 0.36, iron).with({"plastic_1", 0.3, 0.4}));
    }
  }
  if (backrest) {  // 등판: 기둥 사이 가로 판 (앉는 판 위 0.2 m)
    parts.push_back(box(0, depth / 2.0 - 0.02, length / 2.0 - 0.12, 0.02, 0.6, 0.06, wood).with({"wood_2", 0.6, 0.35}));
  }
  return parts;
}

}  // namespace srf_simulator
