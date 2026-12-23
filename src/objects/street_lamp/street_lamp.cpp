#include "srf_simulator/objects/street_lamp/street_lamp.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

namespace {
// 등 (흰 빛 갓 — 켜진 것처럼): 발광 세기는 seed 로 조금
SolidPart bulb(double x, double y, double z0, double h, double r, Variation& v) {
  SolidPart lamp = cyl(x, y, r, z0, h, {0.96, 0.96, 0.92}, false).with({"plastic_1", 0.2, 0.6});
  lamp.emission = 0.5 + 0.2 * v.uniform(0.0, 1.0);
  return lamp;
}
}  // namespace

StreetLamp::StreetLamp(double height, unsigned seed) : Solid(worn(make_parts(height, seed), seed, Wear::metal()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> StreetLamp::make_parts(double height, unsigned seed) {
  Variation v(seed);
  const int kind = v.pick(4);
  const bool square_foot = kind == 1 || kind == 3;  // 사각 받침 · 둥근 받침
  std::vector<SolidPart> parts{square_foot ? box(0, 0, 0.09, 0.09, 0.0, 0.04, {0.45, 0.45, 0.47}).with({"metal_3", 0.2, 0.5})
                                           : cyl(0, 0, 0.09, 0.0, 0.04, {0.45, 0.45, 0.47}).with({"metal_3", 0.2, 0.5})};
  const double post_top = kind == 2 ? height - 0.12 : height - 0.04;
  parts.push_back(cyl(0, 0, 0.035, 0.04, post_top - 0.04, {1.0, 1.0, 1.0}).with({"stripes_red.png", 0.2, 0.2}).rough(roughness::kPaint));  // 기둥
  const auto arm = [&](double sx) {  // 팔 (앞으로 · 뒤로)
    return box(sx * 0.1, 0, 0.1, 0.012, height - 0.12, 0.025, {0.2, 0.2, 0.22}, false).with({"metal_2", 0.3, 0.5});
  };
  switch (kind) {
    case 0:  // 팔 하나
      parts.push_back(arm(1.0));
      parts.push_back(bulb(0.2, 0, height - 0.2, 0.06, 0.06, v));
      break;
    case 1:  // 팔 둘 (양쪽)
      for (const double sx : {-1.0, 1.0}) {
        parts.push_back(arm(sx));
        parts.push_back(bulb(sx * 0.2, 0, height - 0.2, 0.06, 0.06, v));
      }
      break;
    case 2:  // 꼭대기 초롱 (팔 없음): 금속 뚜껑 · 유리 초롱
      parts.push_back(cyl(0, 0, 0.05, height - 0.12, 0.02, {0.2, 0.2, 0.22}, false).with({"metal_2", 0.3, 0.5}));
      parts.push_back(bulb(0, 0, height - 0.1, 0.14, 0.07, v));
      parts.push_back(cyl(0, 0, 0.09, height + 0.04, 0.02, {0.2, 0.2, 0.22}, false).with({"metal_2", 0.3, 0.5}));
      break;
    default: {  // 긴 팔 + 납작 LED 판
      parts.push_back(box(0.12, 0, 0.12, 0.012, height - 0.12, 0.025, {0.2, 0.2, 0.22}, false).with({"metal_2", 0.3, 0.5}));
      SolidPart panel = box(0.22, 0, 0.1, 0.03, height - 0.1, 0.03, {0.96, 0.96, 0.92}, false).with({"plastic_1", 0.2, 0.6});
      panel.emission = 0.5 + 0.2 * v.uniform(0.0, 1.0);
      parts.push_back(panel);
      break;
    }
  }
  return parts;
}

}  // namespace srf_simulator
