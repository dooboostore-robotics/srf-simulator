#include "srf_simulator/objects/pallet/pallet.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

Pallet::Pallet(double length, double width, unsigned seed) : Solid(make_parts(length, width, seed), 22.0) {}

std::vector<SolidPart> Pallet::make_parts(double length, double width, unsigned seed) {
  Variation v(seed);
  const Color wood = v.shade({0.72, 0.56, 0.38}, 0.12), old{wood[0] * 0.8, wood[1] * 0.82, wood[2] * 0.86}, steel{0.4, 0.38, 0.36};
  const std::string grain = v.material("wood", {2, 3});
  std::vector<SolidPart> parts;
  Pile fresh, worn_boards, nails;
  const double hl = length / 2.0, hw = width / 2.0, board = 0.0105;  // 널 두께의 반
  for (int i = 0; i < 7; ++i) {
    const double x = (hl - 0.05) * (i / 3.0 - 1.0), half = i % 2 == 0 ? 0.05 : 0.045;
    Pile& pile = v.chance(0.3) ? worn_boards : fresh;
    pile.add(rounded_box(half, hw - v.uniform(0.0, 0.006), board, 0.002, 1), x, 0, 0.15 - board, v.uniform(-0.006, 0.006));
    for (const double y : {-hw + 0.05, 0.0, hw - 0.05}) for (const double dx : {-0.025, 0.025}) nails.add(lathe({{0.004, 0.0}, {0.004, 0.0008}, {0.0, 0.0012}}, 6), x + dx, y + v.uniform(-0.008, 0.008), 0.15);
  }
  for (const double y : {-hw + 0.05, 0.0, hw - 0.05}) {
    fresh.add(rounded_box(hl, 0.045, 0.054, 0.003, 1), 0, y, 0.075);
    parts.push_back(hidden(box(0, y, hl, 0.045, 0.0, 0.129, wood)));
  }
  for (const double x : {-hl + 0.05, 0.0, hl - 0.05}) (v.chance(0.4) ? worn_boards : fresh).add(rounded_box(0.05, hw, board, 0.002, 1), x, 0, board);
  parts.push_back(fresh.part(wood, {grain, 0.5, 0.05})), parts.push_back(worn_boards.part(old, {grain, 0.4, 0.03}));
  parts.push_back(nails.part(steel, {"metal_2", 0.1, 0.4}));
  parts.push_back(hidden(box(0, 0, hl, hw, 0.129, 0.021, wood)));
  return parts;
}
}  // namespace srf_simulator
