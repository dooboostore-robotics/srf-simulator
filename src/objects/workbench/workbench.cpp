#include "srf_simulator/objects/workbench/workbench.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

Workbench::Workbench(double depth, double width, double height, unsigned seed) : Solid(worn(make_parts(depth, width, height, seed), seed, {4.0, 1.5, 0.0, 0.0, 0.05}), 62.0) {}

std::vector<SolidPart> Workbench::make_parts(double depth, double width, double height, unsigned seed) {
  Variation v(seed);
  const double hx = depth / 2.0, hy = width / 2.0, side = seed % 2U == 0U ? 1.0 : -1.0;
  const Color paint = v.shade({0.13, 0.2, 0.3}, 0.1), wood = v.shade({0.74, 0.56, 0.36}, 0.08), dark{0.12, 0.13, 0.14}, boxes[] = {{0.62, 0.06, 0.05}, {0.06, 0.16, 0.4}, {0.1, 0.1, 0.11}};
  const Surface coat{"metal_2", 0.6, 0.4, 1.0, 0.3};
  std::vector<SolidPart> parts;
  parts.push_back(mesh_part(rounded_box(hx, hy, 0.02, 0.006, 2), 0, 0, height - 0.02, wood).with({v.material("wood", {1, 4}), 0.7, 0.2}));
  parts.push_back(hidden(box(0, 0, hx, hy, height - 0.04, 0.04, wood)));
  Pile frame, steel, black, chest;
  for (const double x : {-1.0, 1.0}) for (const double y : {-1.0, 1.0}) {
    const double lx = x * (hx - 0.05), ly = y * (hy - 0.06);
    frame.add(bar({lx, ly, 0.05}, {lx, ly, height - 0.04}, 0.02, 0.02, 0.004)), black.add(foot(0.022, 0.05), lx, ly);
    parts.push_back(hidden(box(lx, ly, 0.02, 0.02, 0.0, height - 0.04, paint)));
  }
  for (const double z : {0.22, height - 0.07}) {
    for (const double x : {-1.0, 1.0}) frame.add(bar({x * (hx - 0.05), -hy + 0.06, z}, {x * (hx - 0.05), hy - 0.06, z}, 0.015, 0.02, 0.003));
    for (const double y : {-1.0, 1.0}) frame.add(bar({-hx + 0.05, y * (hy - 0.06), z}, {hx - 0.05, y * (hy - 0.06), z}, 0.015, 0.02, 0.003));
  }
  frame.add(rounded_box(hx - 0.05, hy - 0.06, 0.003, 0.001, 1), 0, 0, 0.243);
  parts.push_back(hidden(box(0, 0, hx - 0.05, hy - 0.06, 0.2, 0.046, paint)));
  // 바이스: 몸통 · 물림 턱 둘 · 나사 손잡이
  const double vy = side * (hy - 0.18), vx = hx - 0.1;
  black.add(rounded_box(0.07, 0.05, 0.03, 0.008, 1), vx, vy, height + 0.03).add(rounded_box(0.018, 0.06, 0.03, 0.004, 1), vx + 0.02, vy, height + 0.085).add(rounded_box(0.018, 0.06, 0.03, 0.004, 1), vx + 0.075, vy, height + 0.085).add(rounded_box(0.06, 0.02, 0.018, 0.004, 1), vx + 0.05, vy, height + 0.055);
  steel.add(tube({{vx + 0.06, vy, height + 0.055}, {vx + 0.17, vy, height + 0.055}}, 0.009, 10)).add(tube({{vx + 0.16, vy - 0.07, height + 0.055}, {vx + 0.16, vy + 0.07, height + 0.055}}, 0.005, 8));
  parts.push_back(hidden(box(vx + 0.02, vy, 0.08, 0.06, height, 0.115, dark)));
  // 공구함: 뚜껑이 솟은 상자 + 손잡이 + 걸쇠
  const double cy = -side * v.uniform(0.1, 0.3), cx = v.uniform(-0.12, 0.0), cz = height;
  chest.add(rounded_box(0.11, 0.225, 0.065, 0.006, 1), cx, cy, cz + 0.065).add(extrude({{-0.108, 0.132}, {0.108, 0.132}, {0.05, 0.185}, {-0.05, 0.185}}, 0.223), cx, cy, cz);
  steel.add(tube({{cx, cy - 0.07, cz + 0.185}, {cx, cy - 0.065, cz + 0.215}, {cx, cy + 0.065, cz + 0.215}, {cx, cy + 0.07, cz + 0.185}}, 0.006, 8));
  for (const double y : {-0.13, 0.13}) steel.add(rounded_box(0.003, 0.014, 0.02, 0.001, 1), cx + 0.112, cy + y, cz + 0.12);
  parts.push_back(hidden(box(cx, cy, 0.11, 0.225, cz, 0.19, dark)));
  parts.push_back(frame.part(paint, coat)), parts.push_back(steel.part({0.68, 0.69, 0.7}, {"brushed_metal", 0.15, 0.6}).metal()), parts.push_back(black.part(dark, coat)), parts.push_back(chest.part(v.shade(boxes[v.pick(3)], 0.06), coat));
  return parts;
}
}  // namespace srf_simulator
