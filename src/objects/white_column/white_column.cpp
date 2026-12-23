#include "srf_simulator/objects/white_column/white_column.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

WhiteColumn::WhiteColumn(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::architecture()), 0.0) {}

// seed 로 정하는 것: 기둥 단면 (둥근 · 여덟모 · 네모) · 아래 받침 (걸레받이 띠 · 받침 덩이 · 없음) · 위 주두 (플레어 띠 · 없음)
//   발자국은 반지름 0.125 m 안 (네모는 한 변 0.236 m), 몸은 그림과 같은 모양 (여덟모 · 네모는 숨은 몸 상자 · 원기둥)
std::vector<SolidPart> WhiteColumn::make_parts(double level, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846, kRadius = 0.125, kSquare = 0.118;
  Variation v(seed);
  const int shape = v.pick(3);  // 0 둥근 · 1 여덟모 · 2 네모 (45° 돌림)
  const int base = v.pick(3);   // 0 걸레받이 띠 (둥근 띠) · 1 네모 받침 덩이 · 2 없음
  const bool capital = v.chance(0.5);
  const int sides = shape == 0 ? 48 : shape == 1 ? 8 : 4;
  const double yaw = shape == 2 ? kPi / 4.0 : 0.0;
  // 가운데 몸 반지름 (꼭짓점 기준): 네모는 한 변 반폭 kSquare 의 √2 배
  const double corner = shape == 2 ? kSquare * std::sqrt(2.0) : kRadius;
  const double inside = shape == 0 ? kRadius : shape == 1 ? kRadius * std::cos(kPi / 8.0) : kSquare;
  const Color paint = v.shade({0.96, 0.96, 0.95}, 0.03);
  const Surface plaster{"plaster_wall", 0.8, 0.12};
  std::vector<SolidPart> parts;
  // 몸: 둥근 기둥은 원기둥 그대로, 여덟모 · 네모는 그림 있는 각기둥 + 같은 모양의 숨은 몸 (부딪힘)
  if (shape == 0) {
    parts.push_back(cyl(0, 0, kRadius, 0.0, level, paint).with(plaster));
  } else {
    parts.push_back(hidden(shape == 1 ? cyl(0, 0, inside, 0.0, level, paint) : box(0, 0, kSquare, kSquare, 0.0, level, paint)));
    parts.push_back(mesh_part(srf_simulator::wrapped_prism(corner, corner, level, sides), 0, 0, 0, paint, yaw).with(plaster));
  }
  // 아래 받침 (바닥에 닿는 쪽)
  if (base == 0) {  // 걸레받이 띠: 바닥에 닿는 아래는 살짝 들어가고, 위 모서리는 둥글게 기둥 면으로 이어진다
    const double e = corner + 0.008;
    parts.push_back(mesh_part(srf_simulator::lathe({{e - 0.008, 0.0}, {e, 0.004}, {e + 0.001, 0.06}, {e - 0.001, 0.072}, {e - 0.004, 0.079}, {e - 0.008, 0.083},
                                                    {e - 0.011, 0.085}},
                                                   sides),
                              0, 0, 0, v.shade({0.82, 0.83, 0.85}, 0.03), yaw)
                        .with({v.material("metal", {2, 3}), 0.2, 0.55}).metal());
  } else if (base == 1) {  // 네모 받침 덩이 (콘크리트 받침)
    const double h = 0.09, hw = (shape == 2 ? kSquare : kRadius) + 0.01;
    parts.push_back(box(0, 0, hw, hw, 0.0, h, v.shade({0.88, 0.88, 0.86}, 0.03)).with({"concrete_1", 1.0, 0.1}));
  }
  // 위 주두: 플레어 띠 (기둥 위에 살짝 넓은 띠)
  if (capital) {
    const double e = corner + 0.006;
    parts.push_back(mesh_part(srf_simulator::lathe({{e - 0.006, level - 0.06}, {e, level - 0.035}, {e + 0.002, level - 0.02}, {e, level - 0.008}, {e - 0.004, level}}, sides),
                              0, 0, 0, paint, yaw)
                        .with(plaster));
  }
  // 벗겨진 칠 · 긁힘 (아래쪽, 카트 · 의자에 부딪힌 자리): 기둥 겉에 붙은 얇은 조각
  for (int i = 0, n = v.pick(4); i < n; ++i) {
    const double a = v.uniform(0.0, 2.0 * kPi), z = v.uniform(0.1, 0.9), w = v.uniform(0.01, 0.03);
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(0.0008, w, v.uniform(0.005, 0.03), 0.0005, 1), 0.0015, seed * 3U + static_cast<unsigned>(i)),
                              (inside + 0.0005) * std::cos(a), (inside + 0.0005) * std::sin(a), z, {1.0, 1.0, 1.0}, a)
                        .with({v.material("plaster", {2, 3}), 0.3, 0.05}));
  }
  return parts;
}

}  // namespace srf_simulator
