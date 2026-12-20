#include "srf_simulator/objects/cabinet/cabinet.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Cabinet::Cabinet(double width, double depth, double cabinet_height, unsigned seed) : Solid(worn(make_parts(width, depth, cabinet_height, seed), seed, Wear::furniture()), 50.0) {}

// seed 마다 고르는 구조: 앞이 서랍 (2 ~ 5 단) 또는 문 두 짝 · 손잡이 (막대 · 움푹 파인 손잡이 · 노브) · 받침 (걸레받이 · 바퀴) · 잠금 · 열린 서랍
std::vector<SolidPart> Cabinet::make_parts(double width, double depth, double cabinet_height, unsigned seed) {
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0, H = cabinet_height;
  const bool doors = v.chance(0.35);
  const int handle = v.pick(3);  // 0 = 막대 · 1 = 움푹 파인 손잡이 · 2 = 노브
  const bool casters = v.chance(0.4);
  const int drawers = 2 + v.pick(4);
  const bool lock = !doors && v.chance(0.3);
  const int open = (!doors && v.chance(0.3)) ? v.pick(drawers) : -1;  // 열린 서랍 (앞으로 4 cm)
  const double base = casters ? 0.07 : 0.06;  // 받침 높이 (몸통 아래)
  const Color steel = v.shade({0.78, 0.80, 0.82}, 0.03), dark{0.25, 0.25, 0.27}, brass{0.8, 0.66, 0.35};
  const Surface metal{"brushed_metal", 0.5, 0.45};
  std::vector<SolidPart> parts{box(0, 0, hx, hy, base, H - base, steel).with(metal),
                               box(0, 0, hx + 0.005, hy + 0.005, H - base - 0.01, 0.012, {0.65, 0.67, 0.7}, false).with({"brushed_metal", 0.5, 0.6})};
  if (casters) {  // 바퀴: 몸통 네 귀퉁이 아래
    for (const double sx : {-1.0, 1.0}) {
      for (const double sy : {-1.0, 1.0}) parts.push_back(cyl(sx * (hx - 0.05), sy * (hy - 0.05), 0.03, 0.0, base, dark).with({"rubber", 0.05, 0.3}));
    }
  } else {  // 걸레받이: 몸통 안쪽으로 들어간 검은 띠
    parts.push_back(box(0, 0, hx - 0.03, hy - 0.03, 0.0, base, dark).with({"plastic_1", 0.3, 0.4}));
  }
  const auto handle_at = [&](double x, double y, double z, double len, bool vertical) {
    if (handle == 0) {  // 막대: 세로면 옆으로 선, 가로면 길게
      if (vertical) parts.push_back(box(x, y, 0.01, 0.007, z, len, dark, false).with({"plastic_1", 0.3, 0.8}));
      else parts.push_back(lying(SolidShape::Capsule, x, y, z, 0.008, len, 1.5707963267948966, dark, false).with({"plastic_1", 0.3, 0.8}));
    } else if (handle == 1) {  // 움푹 파인 손잡이: 어두운 홈
      parts.push_back(box(x - 0.002, y, 0.002, vertical ? 0.012 : len / 2.0, z, vertical ? len : 0.012, dark, false));
    } else {  // 노브
      parts.push_back(sphere(x + 0.008, y, 0.012, z, brass, false).with({"brushed_metal", 0.1, 0.8}));
    }
  };
  if (doors) {  // 문 두 짝 (가운데 이음매)
    for (const double sy : {-1.0, 1.0}) parts.push_back(box(hx + 0.006, sy * hy / 2.0, 0.006, hy / 2.0 - 0.008, base + 0.01, H - base - 0.02, steel, false).with(metal));
    parts.push_back(box(hx + 0.002, 0, 0.002, 0.003, base, H - base, dark, false));
    for (const double sy : {-1.0, 1.0}) handle_at(hx + 0.014, sy * 0.04, H * 0.5, H * 0.14, true);
  } else {  // 서랍
    const double pitch = (H - base - 0.04) / drawers;
    for (int i = 0; i < drawers; ++i) {
      const double z = base + 0.02 + i * pitch, ox = i == open ? 0.04 : 0.0;
      parts.push_back(box(hx + 0.006 + ox, 0, 0.006, hy - 0.03, z + 0.006, pitch - 0.012, {0.84, 0.85, 0.87}, false).with(metal));
      if (ox > 0.0) parts.push_back(box(hx - 0.03, 0, 0.03, hy - 0.05, z + 0.02, pitch * 0.5, {0.55, 0.56, 0.58}, false));  // 열린 서랍 안쪽
      handle_at(hx + 0.03 + ox, 0, z + pitch * 0.72, hy * 0.6, false);
      if (lock && i == drawers - 1) parts.push_back(sphere(hx + 0.01, hy - 0.08, 0.009, z + pitch * 0.25, brass, false).with({"brushed_metal", 0.1, 0.8}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
