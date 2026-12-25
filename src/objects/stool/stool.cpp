#include "srf_simulator/objects/stool/stool.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

Stool::Stool(double radius, double height, unsigned seed, bool solid) : Solid(worn(make_parts(radius, height, seed, solid), seed, Wear{3.0, 2.0, 0.0, 0.0008, 0.05, 12.0}), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> Stool::make_parts(double radius, double height, unsigned seed, bool solid) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  // 앉는 판: 둥근 · 네모 (바로 아래 다리 자리는 같다). 다리: 세 개 · 네 개, 다리 사이 가로대 (있는 것 · 없는 것)
  const bool square = v.chance(0.4), four = v.chance(0.5), stretcher = v.chance(0.5);
  const Surface leather{v.material("leather", {1, 2, 3}), 0.4, 0.2};
  const Color seat = v.shade({0.55, 0.25, 0.65}, 0.08), metal = v.shade({0.7, 0.7, 0.72}, 0.05);
  using namespace fittings;
  std::vector<SolidPart> parts;
  Pile frame, rubber, plate;
  const auto stuffed = [radius](Vec3f p) { const double d = std::hypot(p[0], p[1]) / radius; return Vec3f{p[0], p[1], p[2] + (p[2] > 0.0 ? 0.008 * std::max(0.0, 1.0 - d * d) - 0.004 : 0.0)}; };  // 가운데가 볼록한 방석
  if (square) {
    parts.push_back(mesh_part(pad(radius * 0.7, radius * 0.7, 0.015, 0.013, 0.02, stuffed), 0, 0, height - 0.015, seat).with(leather));
    if (solid) parts.push_back(hidden(box(0, 0, radius * 0.7, radius * 0.7, height - 0.03, 0.03, seat)));  // 메시는 부딪히지 않는다
    plate.add(rounded_box(radius * 0.66, radius * 0.66, 0.004, 0.002, 1), 0, 0, height - 0.034);
  } else {
    parts.push_back(mesh_part(lathe({{0.0, 0.0}, {radius - 0.008, 0.0}, {radius, 0.007}, {radius, 0.017}, {radius - 0.007, 0.0255}, {0.6 * radius, 0.031}, {0.12 * radius, 0.0325}, {0.0, 0.029}}, 44), 0, 0, height - 0.03, seat).with(leather));
    parts.push_back(mesh_part(ring(radius - 0.001, 0.003), 0, 0, height - 0.012, {0.72 * seat[0], 0.72 * seat[1], 0.72 * seat[2]}).with(leather));  // 박음질 띠
    if (solid) parts.push_back(hidden(cyl(0, 0, radius, height - 0.03, 0.03, seat)));
    plate.add(lathe({{0.0, 0.0}, {0.82 * radius, 0.0}, {0.82 * radius, 0.008}, {0.0, 0.008}}, 28), 0, 0, height - 0.038);
  }
  const int legs = four ? 4 : 3;
  const double turn = v.uniform(0.0, 2.0 * kPi), leg_r = 0.7 * radius;
  std::vector<std::array<double, 2>> foot;
  for (int i = 0; i < legs; ++i) {  // 세 다리 · 네 다리 (금속 막대)
    const double angle = turn + 2.0 * kPi * i / legs + v.uniform(-0.08, 0.08);
    foot.push_back({leg_r * std::cos(angle), leg_r * std::sin(angle)});
    if (solid) parts.push_back(hidden(cyl(foot.back()[0], foot.back()[1], 0.008, 0.0, height - 0.03, metal)));
    frame.add(tube({{foot.back()[0], foot.back()[1], 0.004}, {foot.back()[0], foot.back()[1], height - 0.036}}, 0.009, 12));
    rubber.add(lathe({{0.0, 0.0}, {0.014, 0.0}, {0.013, 0.018}, {0.0095, 0.022}}, 14), foot.back()[0], foot.back()[1], 0.0);
  }
  if (stretcher) {  // 발을 올리는 고리 (가운데 높이)
    frame.add(ring(leg_r + 0.004, 0.0065, 40), 0, 0, height * 0.3);
    for (int i = 0; solid && i < legs; ++i) {  // 부딪히는 것은 다리 사이의 곧은 막대
      const auto& a = foot[static_cast<std::size_t>(i)];
      const auto& b = foot[static_cast<std::size_t>((i + 1) % legs)];
      const double dx = b[0] - a[0], dy = b[1] - a[1];
      parts.push_back(hidden(box((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, std::hypot(dx, dy) * 0.45, 0.006, height * 0.3 - 0.006, 0.012, metal, true, std::atan2(dy, dx))));
    }
  } else {
    for (int i = 0; i < legs; ++i) {  // 방석 밑의 받침살
      const auto& a = foot[static_cast<std::size_t>(i)];
      frame.add(tube({{a[0], a[1], height - 0.12}, {0.25 * a[0], 0.25 * a[1], height - 0.036}}, 0.006, 8));
    }
  }
  parts.push_back(frame.part(metal, {"metal_3", 0.2, 0.5}).metal());
  parts.push_back(rubber.part({0.08, 0.08, 0.08}, {"rubber", 0.1, 0.1}));
  parts.push_back(plate.part({0.14, 0.14, 0.15}, {"plastic_1", 0.3, 0.3}));
  for (auto& part : parts) part.sensed = part.collides = solid;
  return parts;
}

}  // namespace srf_simulator
