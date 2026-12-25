#include "srf_simulator/objects/table/table.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Table::Table(double width, double depth, unsigned seed) : Solid(worn(make_parts(width, depth, seed), seed, Wear::furniture()), 45.0) {}

// seed 마다 고르는 구조: 상판 (테두리 캡슐 둘린 판 · 널빤지 여럿 · 모서리 각진 판) · 다리 (철제 받침 · 사각 기둥 넷 · 나무 측판)
std::vector<SolidPart> Table::make_parts(double width, double depth, unsigned seed) {
  using namespace fittings;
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
      board(parts, box(0, y, hx - 0.02, pw / 2.0 - 0.003, 0.71, 0.04, v.shade({0.62, 0.42, 0.28}, 0.06)).with({"wood", 1.2, 0.45}), 0.004);
    }
  } else {
    // 각진 판 (top 2) 은 두꺼운 판으로 — 테두리 캡슐 판과 한눈에 구분된다
    const double slab_h = top == 2 ? 0.07 : 0.04, slab_z = 0.75 - slab_h;
    const Surface grain{"wood", 1.2, 0.45};
    if (top == 0) {  // 반달로 깎은 테두리까지 한 판
      parts.push_back(mesh_part(rounded_box(hx, hy, 0.02, 0.019, 4), 0, 0, 0.73, walnut).with(grain));
      parts.push_back(hidden(box(0, 0, hx - 0.02, hy - 0.02, slab_z, slab_h, walnut)));
    } else {
      board(parts, box(0, 0, hx - 0.02, hy - 0.02, slab_z, slab_h, walnut).with(grain), 0.005);
    }
    if (top == 0) {  // 테두리 캡슐
      for (const double sy : {-1.0, 1.0}) parts.push_back(hidden(lying(SolidShape::Capsule, 0, sy * (hy - 0.02), 0.73, 0.02, width - 0.04, 0.0, walnut)));
      for (const double sx : {-1.0, 1.0}) parts.push_back(hidden(lying(SolidShape::Capsule, sx * (hx - 0.02), 0, 0.73, 0.02, depth - 0.04, 1.5707963267948966, walnut)));
    }
  }
  for (const double sx : {-1.0, 1.0}) {
    const double x = sx * (hx - 0.35);
    if (legs == 0) {  // 철제 받침: 발판 · 기둥 · 가로대
      const Surface brushed{"brushed_metal", 0.4, 0.7};
      board(parts, box(x, 0, 0.04, hy * 0.7, 0.0, 0.03, steel).with(brushed).metal(), 0.008);
      board(parts, box(x, 0, 0.03, 0.05, 0.03, 0.68, steel).with(brushed).metal(), 0.008);
      board(parts, box(x, 0, 0.03, hy * 0.6, 0.68, 0.03, steel).with(brushed).metal(), 0.006);
      Pile weld, screws;  // 기둥 위아래의 삼각 받침판 · 볼트
      for (const double sy : {-1.0, 1.0}) {
        weld.add(extrude({{0.0, 0.0}, {0.12, 0.0}, {0.0, 0.12}}, 0.004), x, sy * 0.05, 0.03, sy * 1.5707963267948966);
        for (const double at : {0.25, 0.5}) screws.add(bolt(0.006), x + 0.018, sy * hy * at, 0.03).add(bolt(0.006), x - 0.018, sy * hy * at, 0.03);
      }
      parts.push_back(weld.part(steel, brushed).metal()), parts.push_back(screws.part({0.3, 0.3, 0.32}, {"plastic_1", 0.2, 0.6}));
    } else if (legs == 1) {  // 사각 기둥 넷 (모서리)
      for (const double sy : {-1.0, 1.0}) board(parts, box(sx * (hx - 0.06), sy * (hy - 0.06), 0.03, 0.03, 0.0, 0.71, walnut).with({"wood", 1.2, 0.45}), 0.006);
    } else {  // 측판: 양옆을 막은 나무 판
      board(parts, box(sx * (hx - 0.05), 0, 0.02, hy - 0.04, 0.0, 0.71, walnut).with({"wood", 1.2, 0.45}), 0.004);
    }
  }
  Pile rails, dark;  // 상판 밑의 가로대 (치마) · 발 고무
  const double under = top == 2 ? 0.68 : 0.71;
  if (legs == 1) {
    for (const double sy : {-1.0, 1.0}) rails.add(rounded_box(hx - 0.09, 0.011, 0.045, 0.003, 1), 0, sy * (hy - 0.06), under - 0.045);
    for (const double sx : {-1.0, 1.0}) rails.add(rounded_box(0.011, hy - 0.09, 0.045, 0.003, 1), sx * (hx - 0.06), 0, under - 0.045);
    for (const double sx : {-1.0, 1.0}) for (const double sy : {-1.0, 1.0}) dark.add(rounded_box(0.032, 0.032, 0.004, 0.002, 1), sx * (hx - 0.06), sy * (hy - 0.06), 0.004);
  } else if (legs == 2) {
    rails.add(rounded_box(hx - 0.07, 0.014, 0.06, 0.003, 1), 0, 0, under - 0.06);
    for (const double sx : {-1.0, 1.0}) dark.add(rounded_box(0.022, hy - 0.05, 0.004, 0.002, 1), sx * (hx - 0.05), 0, 0.004);
  } else {
    rails.add(rounded_box(hx - 0.32, 0.03, 0.012, 0.003, 1), 0, 0, under - 0.012);
  }
  parts.push_back(rails.part(v.shade({0.52, 0.35, 0.23}, 0.03), {"wood", 1.2, 0.35}));
  if (legs != 0) parts.push_back(dark.part({0.1, 0.1, 0.1}, {"rubber", 0.1, 0.1}));
  return parts;
}

}  // namespace srf_simulator
