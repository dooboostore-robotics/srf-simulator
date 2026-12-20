#include "srf_simulator/objects/pillar/pillar.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

Pillar::Pillar(double pillar_radius, double pillar_height, unsigned seed)
    : Solid(worn(make_parts(pillar_radius, pillar_height, seed), seed, Wear::architecture()), 0) {}

// seed 로 정하는 것: 기둥 단면 (곧은 둥근 · 위로 가늘어지는 · 홈 파인 (flute) · 네모) · 아래 받침 (둥근 판 · 네모 받침 · 없음) · 위 주두 (띠 · 없음)
//   발자국은 반지름 pillar_radius 안 (네모는 한 변 2r 가 아니라 반폭 r — 꼭짓점이 반지름 r·√2 로 대각선에 선다)
std::vector<SolidPart> Pillar::make_parts(double pillar_radius, double pillar_height, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  const int shape = v.pick(4);  // 0 곧은 둥근 · 1 위로 가늘어짐 · 2 홈 파인 (16 홈) · 3 네모
  const int base = v.pick(3);   // 0 둥근 받침 판 · 1 네모 받침 · 2 없음
  const bool capital = v.chance(0.5);
  const double r = pillar_radius, h = pillar_height;
  const Surface plaster{"plaster_wall", 1.2, 0.08};
  const Color paint{0.82, 0.82, 0.8};
  std::vector<SolidPart> parts;
  // 몸
  switch (shape) {
    case 0: parts.push_back(cyl(0, 0, r, 0.0, h, paint).with(plaster)); break;
    case 1: {  // 위로 가늘어짐: 몸은 겹친 원기둥 넷 (부딪힘), 보이는 것은 그 모양의 원뿔 옆면
      for (int i = 0; i < 4; ++i) {
        const double f = 1.0 - 0.18 * (i + 0.5) / 4.0;
        parts.push_back(hidden(cyl(0, 0, r * f, h * i / 4.0, h / 4.0, paint)));
      }
      parts.push_back(mesh_part(srf_simulator::wrapped_prism(r, r * 0.82, h, 48), 0, 0, 0, paint).with(plaster));
      break;
    }
    case 2: {  // 홈 파인 몸: 바깥 반지름 r, 홈 자리는 안쪽으로 들어간다 (부딪힘은 안쪽 원기둥)
      parts.push_back(hidden(cyl(0, 0, r * 0.95, 0.0, h, paint)));
      parts.push_back(mesh_part(srf_simulator::wrapped_prism(r, r, h, 96, [](double a, double) { return 1.0 - 0.05 * (0.5 + 0.5 * std::cos(16.0 * a)); }), 0, 0, 0, paint)
                          .with(plaster));
      break;
    }
    default: {  // 네모: 반폭 r, 45° 돌려 세운 각기둥 (꼭짓점 r√2)
      parts.push_back(hidden(box(0, 0, r, r, 0.0, h, paint)));
      parts.push_back(mesh_part(srf_simulator::wrapped_prism(r * std::sqrt(2.0), r * std::sqrt(2.0), h, 4), 0, 0, 0, paint, kPi / 4.0).with(plaster));
      break;
    }
  }
  // 아래 받침
  if (base == 0) {
    parts.push_back(cyl(0, 0, r * 1.04, 0.0, 0.1, {0.35, 0.35, 0.36}, false).with({"plastic_1", 0.3, 0.3}));
  } else if (base == 1) {
    parts.push_back(box(0, 0, r * 1.02, r * 1.02, 0.0, 0.1, {0.35, 0.35, 0.36}).with({"plastic_1", 0.3, 0.3}));
  }
  // 위 주두: 띠 (살짝 넓은 덮개)
  if (capital) {
    parts.push_back(cyl(0, 0, r * 1.03, h - 0.07, 0.07, {0.9, 0.9, 0.88}, false).with({"plaster_wall", 1.2, 0.08}));
  }
  return parts;
}

}  // namespace srf_simulator
