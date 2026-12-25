#include "srf_simulator/objects/sorting_basket/sorting_basket.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

SortingBasket::SortingBasket(double length, double width, double height, std::array<double, 3> color, unsigned seed) : Solid(make_parts(length, width, height, color, seed), 1.1) {}

std::vector<SolidPart> SortingBasket::make_parts(double length, double width, double height, std::array<double, 3> color, unsigned seed) {
  Variation v(seed);
  const Color paint = v.shade(color, 0.08), dark{paint[0] * 0.25, paint[1] * 0.25, paint[2] * 0.25};
  const double hx = length / 2.0, hy = width / 2.0, t = 0.0025, foot = 0.012;  // 바닥이 테보다 foot 만큼 좁다
  std::vector<SolidPart> parts;
  Pile shell, holes;
  shell.add(rounded_box(hx - foot, hy - foot, t, 0.002, 1), 0, 0, 0.004);
  parts.push_back(hidden(box(0, 0, hx - foot, hy - foot, 0.0, 0.007, paint)));
  for (int k = 0; k < 4; ++k) {
    const double a = k * kPi / 2.0, half = k % 2 == 0 ? hx : hy, out = k % 2 == 0 ? hy : hx, tilt = std::atan2(foot, height);
    const auto place = [&](double x, double y, double z, const std::shared_ptr<const Mesh>& mesh, Pile& pile, double roll) { pile.add(mesh, x * std::cos(a) + y * std::sin(a), x * std::sin(a) - y * std::cos(a), z, a, 0, roll); };
    place(0, out - foot / 2.0 - t, height / 2.0, grid_box(half - foot / 2.0, t, height / 2.0, 0.6), shell, tilt);
    place(0, out - 0.004, height - 0.007, rounded_box(half, 0.007, 0.007, 0.004, 1), shell, 0);
    const int ribs = k % 2 == 0 ? 7 : 5;
    for (int i = 0; i < ribs; ++i) place((half - 0.03) * (2.0 * i / (ribs - 1) - 1.0), out - foot / 2.0 + 0.002, height * 0.42, rounded_box(0.004, 0.003, height * 0.36, 0.0015, 1), shell, tilt);
    if (k % 2 == 1) place(0, out - 0.002, height * 0.74, rounded_box(0.045, 0.0035, 0.011, 0.0034, 1), holes, 0);  // 손잡이 구멍 자리
    SolidPart side = hidden(box(k % 2 == 0 ? 0.0 : (k == 1 ? 1.0 : -1.0) * (out - 0.006), k % 2 == 1 ? 0.0 : (k == 0 ? -1.0 : 1.0) * (out - 0.006), half, 0.004, 0.006, height - 0.006, paint, true, a));
    parts.push_back(side);  // 벽은 바닥 판 위에서 시작한다: 땅에는 바닥 판만 닿는다 (닿는 자리 20 → 4)
  }
  parts.push_back(shell.part(paint, {"plastic_1", 0.2, 0.4})), parts.push_back(holes.part(dark, {"plastic_1", 0.2, 0.1}));
  return parts;
}
}  // namespace srf_simulator
