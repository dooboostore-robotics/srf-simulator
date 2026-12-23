#include "srf_simulator/objects/table/table.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Table::Table(double width, double depth, unsigned seed) : Solid(worn(make_parts(width, depth, seed), seed, Wear::furniture()), 45.0) {}

// seed 마다 고르는 구조: 상판 (테두리 캡슐 둘린 판 · 널빤지 여럿 · 모서리 각진 판) · 다리 (철제 받침 · 사각 기둥 넷 · 나무 측판)
std::vector<SolidPart> Table::make_parts(double width, double depth, unsigned seed) {
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0;
  const Color walnut = v.shade({0.62, 0.42, 0.28}, 0.05), steel{0.75, 0.77, 0.8};
  // 상판 · 다리 조합을 seed % 9 로 돌려 8 seed 가 모두 다른 실루엣이 되게 한다
  const int combo = static_cast<int>(seed % 9);
  const int legs = combo % 3, top = combo / 3;  // top: 0 = 테두리 캡슐 · 1 = 널빤지 · 2 = 각진 판. legs: 0 = 철제 받침 · 1 = 사각 기둥 · 2 = 측판
  std::vector<SolidPart> parts;
  if (top == 1) {  // 널빤지: 2 ~ 4 장, 사이 틈 6 mm
    const int planks = 2 + v.pick(3);
    const double pw = (depth - 0.04) / planks;
    for (int i = 0; i < planks; ++i) {
      const double y = -hy + 0.02 + (i + 0.5) * pw;
      parts.push_back(box(0, y, hx - 0.02, pw / 2.0 - 0.003, 0.71, 0.04, v.shade({0.62, 0.42, 0.28}, 0.06)).with({"wood", 1.2, 0.45}));
    }
  } else {
    // 각진 판 (top 2) 은 두꺼운 판으로 — 테두리 캡슐 판과 한눈에 구분된다
    const double slab_h = top == 2 ? 0.07 : 0.04, slab_z = 0.75 - slab_h;
    parts.push_back(box(0, 0, hx - 0.02, hy - 0.02, slab_z, slab_h, walnut).with({"wood", 1.2, 0.45}));
    if (top == 0) {  // 테두리 캡슐
      for (const double sy : {-1.0, 1.0}) parts.push_back(lying(SolidShape::Capsule, 0, sy * (hy - 0.02), 0.73, 0.02, width - 0.04, 0.0, walnut).with({"wood", 1.2, 0.45}));
      for (const double sx : {-1.0, 1.0}) parts.push_back(lying(SolidShape::Capsule, sx * (hx - 0.02), 0, 0.73, 0.02, depth - 0.04, 1.5707963267948966, walnut).with({"wood", 1.2, 0.45}));
    }
  }
  for (const double sx : {-1.0, 1.0}) {
    const double x = sx * (hx - 0.35);
    if (legs == 0) {  // 철제 받침: 발판 · 기둥 · 가로대
      parts.push_back(box(x, 0, 0.04, hy * 0.7, 0.0, 0.03, steel).with({"brushed_metal", 0.4, 0.7}).metal());
      parts.push_back(box(x, 0, 0.03, 0.05, 0.03, 0.68, steel).with({"brushed_metal", 0.4, 0.7}).metal());
      parts.push_back(box(x, 0, 0.03, hy * 0.6, 0.68, 0.03, steel).with({"brushed_metal", 0.4, 0.7}).metal());
    } else if (legs == 1) {  // 사각 기둥 넷 (모서리)
      for (const double sy : {-1.0, 1.0}) parts.push_back(box(sx * (hx - 0.06), sy * (hy - 0.06), 0.03, 0.03, 0.0, 0.71, walnut).with({"wood", 1.2, 0.45}));
    } else {  // 측판: 양옆을 막은 나무 판
      parts.push_back(box(sx * (hx - 0.05), 0, 0.02, hy - 0.04, 0.0, 0.71, walnut).with({"wood", 1.2, 0.45}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
