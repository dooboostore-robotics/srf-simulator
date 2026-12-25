#include "srf_simulator/objects/cabinet/cabinet.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Cabinet::Cabinet(double width, double depth, double cabinet_height, unsigned seed) : Solid(worn(make_parts(width, depth, cabinet_height, seed), seed, Wear::furniture()), 50.0) {}

// seed 마다 고르는 구조: 앞이 서랍 (2 ~ 5 단) 또는 문 두 짝 · 손잡이 (막대 · 움푹 파인 · 노브) · 받침 (걸레받이 · 바퀴) · 잠금
//   앞판 · 손잡이는 몸통 안쪽 (bx) 에서 붙여 전체 폭 (생성자 인자) 을 넘지 않는다
std::vector<SolidPart> Cabinet::make_parts(double width, double depth, double cabinet_height, unsigned seed) {
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0, H = cabinet_height, bx = hx - 0.03;
  const bool doors = v.chance(0.35);
  const int handle = v.pick(3);  // 0 = 막대 · 1 = 움푹 파인 손잡이 · 2 = 노브
  const bool casters = v.chance(0.4);
  const int drawers = 2 + v.pick(4);
  const bool lock = !doors && v.chance(0.3);
  const double base = casters ? 0.07 : 0.06;  // 받침 높이 (몸통 아래)
  const Color steel = v.shade({0.78, 0.80, 0.82}, 0.03), dark{0.25, 0.25, 0.27}, brass{0.8, 0.66, 0.35};
  const Surface metal{"brushed_metal", 0.5, 0.45};
  using namespace fittings;
  std::vector<SolidPart> parts;
  Pile bars, brassy, shadow, rubber, tabs;  // 손잡이 · 노브 · 어두운 틈 · 바퀴 · 이름표 틀
  board(parts, box(0, 0, bx, hy, base, H - base, steel).with(metal), 0.006);
  parts.push_back(mesh_part(rounded_box(hx - 0.002, hy + 0.004, 0.006, 0.004, 2), 0, 0, H - 0.006, v.shade({0.7, 0.72, 0.75}, 0.02)).with(metal));  // 윗판
  parts.push_back(hidden(box(0, 0, hx, hy + 0.005, H - base - 0.01, 0.012, {0.65, 0.67, 0.7}, false)));
  if (casters) {  // 바퀴: 몸통 네 귀퉁이 아래
    for (const double sx : {-1.0, 1.0}) {
      for (const double sy : {-1.0, 1.0}) {
        const double x = sx * (bx - 0.05), y = sy * (hy - 0.05);
        parts.push_back(hidden(cyl(x, y, 0.03, 0.0, base, dark)));
        rubber.add(tyre(0.025, 0.010, 0.014), x, y, 0.025);
        bars.add(rounded_box(0.024, 0.024, 0.003, 0.002, 1), x, y, base - 0.003);
        for (const double side : {-1.0, 1.0}) bars.add(rounded_box(0.011, 0.0015, 0.022, 0.001, 1), x, y + side * 0.013, 0.043);
      }
    }
  } else {  // 걸레받이: 몸통 안쪽으로 들어간 검은 띠
    board(parts, box(0, 0, bx - 0.03, hy - 0.03, 0.0, base, dark).with({"plastic_1", 0.3, 0.4}));
  }
  const auto handle_at = [&](double x, double y, double z, double len, bool vertical) {
    const double h = len / 2.0;
    if (handle == 0) {  // 막대: 두 다리로 붙은 둥근 막대
      if (vertical) bars.add(tube({{x, y, z}, {x + 0.012, y, z + 0.008}, {x + 0.012, y, z + len - 0.008}, {x, y, z + len}}, 0.005));
      else bars.add(tube({{x, y - h, z}, {x + 0.012, y - h + 0.008, z}, {x + 0.012, y + h - 0.008, z}, {x, y + h, z}}, 0.005));
    } else if (handle == 1) {  // 움푹 파인 손잡이: 어두운 홈 + 위쪽 입술
      const double hw = vertical ? 0.012 : h, hh = vertical ? h : 0.012;
      shadow.add(rounded_box(0.0012, hw, hh, 0.001, 1), x, y, vertical ? z + h : z);
      bars.add(rounded_box(0.005, hw + 0.004, 0.0025, 0.002, 1), x, y, (vertical ? z + h : z) + hh);
    } else {  // 노브
      brassy.add(lathe({{0.012, 0.0}, {0.006, 0.003}, {0.006, 0.010}, {0.013, 0.014}, {0.014, 0.020}, {0.009, 0.025}, {0.0, 0.026}}, 18), x, y, z, 0.0, 1.5707963267948966);
    }
  };
  const Color front = v.shade({0.84, 0.85, 0.87}, 0.02);
  if (doors) {  // 문 두 짝 (가운데 이음매)
    for (const double sy : {-1.0, 1.0}) {
      board(parts, box(bx + 0.006, sy * hy / 2.0, 0.006, hy / 2.0 - 0.006, base + 0.01, H - base - 0.026, front, false).with(metal), 0.004);
      for (const double at : {0.15, 0.82}) bars.add(lathe({{0.0, 0.0}, {0.006, 0.0}, {0.006, 0.06}, {0.0, 0.06}}, 10), bx + 0.008, sy * (hy - 0.002), base + (H - base) * at);  // 경첩
      for (int i = 0; i < 5; ++i) shadow.add(rounded_box(0.0008, hy * 0.22, 0.003, 0.0006, 1), bx + 0.0125, sy * hy / 2.0, base + 0.1 + i * 0.016);  // 숨구멍
    }
    for (const double sy : {-1.0, 1.0}) handle_at(bx + 0.012, sy * 0.04, H * 0.5, H * 0.14, true);
  } else {  // 서랍
    const double pitch = (H - base - 0.04) / drawers;
    for (int i = 0; i < drawers; ++i) {
      const double z = base + 0.02 + i * pitch;
      board(parts, box(bx + 0.006, 0, 0.006, hy - 0.012, z + 0.003, pitch - 0.006, front, false).with(metal), 0.004);
      handle_at(bx + 0.012, 0, z + pitch * 0.62, hy * 0.6, false);
      tabs.add(rounded_box(0.0012, 0.036, 0.015, 0.001, 1), bx + 0.0125, 0, z + pitch * 0.82);  // 이름표
      bars.add(rounded_box(0.0008, 0.041, 0.020, 0.0006, 1), bx + 0.0122, 0, z + pitch * 0.82);
      if (lock && i == drawers - 1) brassy.add(lathe({{0.010, 0.0}, {0.010, 0.004}, {0.008, 0.005}, {0.0, 0.005}}, 16), bx + 0.012, hy - 0.08, z + pitch * 0.82, 0.0, 1.5707963267948966);
    }
  }
  shadow.add(rounded_box(0.0006, hy - 0.004, (H - base) / 2.0 - 0.01, 0.0004, 1), bx + 0.0004, 0, base + (H - base) / 2.0);  // 앞판 뒤의 틈
  parts.push_back(shadow.part({0.05, 0.05, 0.06}).rough(0.8));
  if (casters || handle != 2 || doors) parts.push_back(bars.part({0.32, 0.33, 0.35}, {"brushed_metal", 0.1, 0.7}).metal());
  if (handle == 2 || lock) parts.push_back(brassy.part(brass, {"brushed_metal", 0.1, 0.8}).metal());
  if (casters) parts.push_back(rubber.part({0.08, 0.08, 0.08}, {"rubber", 0.05, 0.3}));
  if (!doors) parts.push_back(tabs.part({0.95, 0.94, 0.9}, {"paper", 0.1, 0.05}));
  return parts;
}

}  // namespace srf_simulator
