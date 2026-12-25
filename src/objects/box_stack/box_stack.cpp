#include "srf_simulator/objects/box_stack/box_stack.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

BoxStack::BoxStack(double length, double width, double box_height, int levels, unsigned seed) : Solid(make_parts(length, width, box_height, levels, seed), 60.0) {}

std::vector<SolidPart> BoxStack::make_parts(double length, double width, double box_height, int levels, unsigned seed) {
  Variation v(seed);
  const Color card = v.shade({0.95, 0.8, 0.62}, 0.07), brown{0.62, 0.43, 0.24}, white{0.85, 0.85, 0.82}, band{0.1, 0.22, 0.45};
  const double hx = length / 6.0, hy = width / 4.0, hz = box_height / 2.0;
  const int missing = v.pick(3);  // 맨 윗단에서 없는 상자 수
  std::vector<SolidPart> parts;
  Pile tones[3], tape, labels, dark, straps;
  for (int k = 0; k < levels; ++k) for (int i = 0; i < 3; ++i) for (int j = 0; j < 2; ++j) {
    if (levels > 1 && k == levels - 1 && i * 2 + j < missing) continue;
    const double x = (i - 1) * 2.0 * hx + v.uniform(-0.004, 0.004), y = (j - 0.5) * 2.0 * hy + v.uniform(-0.004, 0.004), z = (2 * k + 1) * hz, yaw = v.uniform(-0.012, 0.012), a = hx - 0.006, b = hy - 0.006, c = hz - 0.001;
    Pile& pile = tones[v.pick(3)];
    pile.add(rounded_box(a, b, c, 0.006, 1), x, y, z, yaw);
    dark.add(grid_box(0.001, b - 0.004, 0.0005, 1.0), x, y, z + c, yaw);  // 덮개가 만난 틈
    tape.add(grid_box(0.024, b + 0.0005, 0.0005, 1.0), x, y, z + c + 0.0004, yaw);
    for (const double s : {-1.0, 1.0}) tape.add(grid_box(0.024, 0.0004, 0.03, 1.0), x, y + s * (b + 0.0003), z + c - 0.03, yaw);
    const double out = j == 0 ? -1.0 : 1.0;
    labels.add(grid_box(0.05, 0.0004, 0.035, 1.0), x + 0.4 * a, y + out * (b + 0.0004), z - 0.02, yaw);
    for (int line = 0; line < 3; ++line) dark.add(grid_box(line == 0 ? 0.035 : 0.025, 0.0004, 0.003, 1.0), x + 0.4 * a, y + out * (b + 0.0009), z + 0.002 - 0.013 * line, yaw);
    parts.push_back(hidden(box(x, y, a, b, z - hz, 2.0 * hz, card, true, yaw)));
  }
  for (const double x : {-hx * 1.5, hx * 1.5}) {  // 옆을 타고 오르는 묶음 끈
    const double top = (levels - (missing > 0 && x < 0.0 && levels > 1 ? 1 : 0)) * box_height, w = 2.0 * hy + 0.002;
    straps.add(sweep({{x, -w, 0.0}, {x, -w, top - 0.004}, {x, -w + 0.01, top + 0.002}, {x, w - 0.01, top + 0.002}, {x, w, top - 0.004}, {x, w, 0.0}}, rounded_rect_section(0.0008, 0.008, 0.0004, 1), {1, 0, 0}));
  }
  const Surface paper{"cardboard_plain", 0.3, 0.03};
  for (int k = 0; k < 3; ++k) {
    const double tone = 0.9 + 0.1 * k;
    SolidPart part = tones[k].part({card[0] * tone, card[1] * tone, card[2] * tone}, paper);
    if (!part.mesh->indices.empty()) parts.push_back(part);
  }
  parts.push_back(tape.part(brown, {"plastic_1", 0.2, 0.5})), parts.push_back(labels.part(white, {"paper", 0.3, 0.1})), parts.push_back(dark.part({0.12, 0.1, 0.09}, {"paper", 0.3, 0.05})), parts.push_back(straps.part(band, {"plastic_1", 0.2, 0.4}));
  return parts;
}
}  // namespace srf_simulator
