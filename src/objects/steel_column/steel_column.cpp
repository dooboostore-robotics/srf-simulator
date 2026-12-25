#include "srf_simulator/objects/steel_column/steel_column.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

SteelColumn::SteelColumn(double width, double height, unsigned seed) : Solid(make_parts(width, height, seed), 0.0) {}

std::vector<SolidPart> SteelColumn::make_parts(double width, double height, unsigned seed) {
  Variation v(seed);
  const Color paint = v.shade({0.72, 0.5, 0.04}, 0.06), bare{0.35, 0.33, 0.31};
  const double h = width / 2.0, t = 0.009, turn = seed % 2U == 0U ? 0.0 : kPi / 2.0;
  std::vector<SolidPart> parts;
  Pile steel, web;
  web.add(rounded_box(h - 0.02, 0.006, height / 2.0, 0.002, 1), 0, 0, height / 2.0, turn);
  Pile flanges;
  for (const double s : {-1.0, 1.0}) flanges.add(rounded_box(t, h - 0.012, height / 2.0, 0.002, 1), s * (h - 0.021) * std::cos(turn), s * (h - 0.021) * std::sin(turn), height / 2.0, turn);
  flanges.add(rounded_box(h - 0.03, h - 0.02, 0.006, 0.002, 1), 0, 0, 1.2, turn).add(rounded_box(h - 0.03, h - 0.02, 0.006, 0.002, 1), 0, 0, height - 0.6, turn);  // 덧댄 판
  steel.add(rounded_box(h + 0.06, h + 0.06, 0.012, 0.003, 1), 0, 0, 0.012);
  for (const double x : {-1.0, 1.0}) for (const double y : {-1.0, 1.0}) steel.add(bolt(0.015), x * (h + 0.035), y * (h + 0.035), 0.024), steel.add(tube({{x * (h + 0.035), y * (h + 0.035), 0.024}, {x * (h + 0.035), y * (h + 0.035), 0.055}}, 0.009, 8));
  const Surface coat{"metal_2", 1.2, 0.35, 1.0, 0.3};
  parts.push_back(web.part(paint, coat)), parts.push_back(flanges.part(paint, coat)), parts.push_back(steel.part(bare, {"metal_2", 0.4, 0.3}));
  for (int side = 0; side < 4; ++side) {  // 보호대: 네 면의 판
    const double a = side * kPi / 2.0;
    parts.push_back(mesh_part(rounded_box(0.004, h, 0.49, 0.003, 1), (h - 0.002) * std::cos(a), (h - 0.002) * std::sin(a), 0.52, {0.95, 0.95, 0.95}, a).with({"hazard.png", 0.4, 0.3}).rough(0.4));
    for (int i = 0; i < 3; ++i) {
      const double s = v.uniform(-0.8, 0.8) * h, x = (h + 0.0023) * std::cos(a) - s * std::sin(a), y = (h + 0.0023) * std::sin(a) + s * std::cos(a);
      SolidPart mark = box(x, y, 0.0004, v.uniform(0.01, 0.05), v.uniform(0.1, 0.8), v.uniform(0.004, 0.02), bare, false, a);
      mark.sensed = false;
      parts.push_back(mark);
    }
  }
  parts.push_back(hidden(box(0, 0, h + 0.002, h + 0.002, 0.0, 1.01, paint))), parts.push_back(hidden(box(0, 0, h - 0.01, h - 0.01, 1.01, height - 1.01, paint)));
  return parts;
}
}  // namespace srf_simulator
