#include "srf_simulator/objects/water_tank/water_tank.hpp"

#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

WaterTank::WaterTank(double radius, double height, unsigned seed) : Solid(worn(make_parts(radius, height, seed), seed, Wear::plastic()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> WaterTank::make_parts(double radius, double height, unsigned seed) {
  Variation v(seed);
  const double lift = 0.12 * height;  // 통 아래 받침 높이
  // 통 옆모양 (반지름 · 높이): 아래 모서리 · 몸통 · 둥근 뚜껑. 회전체
  const std::vector<Vec2f> profile{{0.85 * radius, lift}, {radius, lift + 0.02 * height}, {radius, 0.88 * height}, {0.92 * radius, 0.95 * height},
                                   {0.5 * radius, height}, {0.0, height}};
  const Color teal = v.shade({0.2, 0.6, 0.6}, 0.06);
  std::vector<SolidPart> parts{mesh_part(lathe(profile, 40), 0, 0, 0, teal).with({"plastic_2", 0.6, 0.3}),
                               hidden(cyl(0, 0, radius * 0.9, 0.0, height, teal)),  // 통 전체의 충돌 (받침 다리는 그림뿐)
                               mesh_part(lathe({{0.0, 0.0}, {0.05, 0.0}, {0.05, 0.02}, {0.0, 0.02}}, 8), 0, 0, 0, {0.2, 0.2, 0.2})};
  for (int i = 0; i < 4; ++i) {  // 받침 다리 넷 (철)
    const double angle = 0.7853981634 + 1.5707963267948966 * i;
    parts.push_back(cyl(0.7 * radius * std::cos(angle), 0.7 * radius * std::sin(angle), 0.03, 0.0, lift, {0.45, 0.45, 0.47}, false).with({"metal_2", 0.3, 0.5}));
  }
  return parts;
}

}  // namespace srf_simulator
