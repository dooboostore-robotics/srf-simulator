#include "srf_simulator/objects/stool/stool.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

Stool::Stool(double radius, double height, unsigned seed, bool solid) : Solid(worn(make_parts(radius, height, seed, solid), seed, Wear::soft()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> Stool::make_parts(double radius, double height, unsigned seed, bool solid) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  // 앉는 판: 둥근 · 네모 (바로 아래 다리 자리는 같다). 다리: 세 개 · 네 개, 다리 사이 가로대 (있는 것 · 없는 것)
  const bool square = v.chance(0.4), four = v.chance(0.5), stretcher = v.chance(0.5);
  const Surface leather{v.material("leather", {1, 2, 3}), 0.4, 0.2};
  const Color seat = v.shade({0.55, 0.25, 0.65}, 0.08), metal = v.shade({0.7, 0.7, 0.72}, 0.05);
  std::vector<SolidPart> parts;
  if (square) {
    parts.push_back(mesh_part(srf_simulator::rounded_box(radius * 0.7, radius * 0.7, 0.015, 0.012, 2), 0, 0, height - 0.015, seat).with(leather));
    if (solid) parts.push_back(hidden(box(0, 0, radius * 0.7, radius * 0.7, height - 0.03, 0.03, seat)));  // 메시는 부딪히지 않는다
  } else {
    parts.push_back(cyl(0, 0, radius, height - 0.03, 0.03, seat).with(leather));
  }
  const int legs = four ? 4 : 3;
  const double turn = v.uniform(0.0, 2.0 * kPi), leg_r = 0.7 * radius;
  std::vector<std::array<double, 2>> foot;
  for (int i = 0; i < legs; ++i) {  // 세 다리 · 네 다리 (금속 막대)
    const double angle = turn + 2.0 * kPi * i / legs + v.uniform(-0.08, 0.08);
    foot.push_back({leg_r * std::cos(angle), leg_r * std::sin(angle)});
    parts.push_back(cyl(foot.back()[0], foot.back()[1], 0.008, 0.0, height - 0.03, metal, false).with({"metal_3", 0.2, 0.5}).metal());
  }
  if (stretcher) {  // 다리 사이를 잇는 가로대 (가운데 높이)
    for (int i = 0; i < legs; ++i) {
      const auto& a = foot[static_cast<std::size_t>(i)];
      const auto& b = foot[static_cast<std::size_t>((i + 1) % legs)];
      const double dx = b[0] - a[0], dy = b[1] - a[1], len = std::hypot(dx, dy);
      const double z = height * 0.3;
      parts.push_back(box((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, len * 0.45, 0.006, z - 0.006, 0.012, metal, false, std::atan2(dy, dx)).with({"metal_3", 0.2, 0.5}).metal());
    }
  }
  for (auto& part : parts) part.sensed = part.collides = solid;
  return parts;
}

}  // namespace srf_simulator
