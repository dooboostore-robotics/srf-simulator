#include "srf_simulator/objects/hopper/hopper.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

Hopper::Hopper(double side, double height, unsigned seed) : Solid(make_parts(side, height, seed), 0.0) {}

std::vector<SolidPart> Hopper::make_parts(double side, double height, unsigned seed) {
  Variation v(seed);
  const Color paint = v.shade(std::array<Color, 4>{{{0.07, 0.17, 0.38}, {0.62, 0.42, 0.05}, {0.08, 0.26, 0.16}, {0.3, 0.32, 0.34}}}[static_cast<std::size_t>(v.pick(4))], 0.08), bare{0.4, 0.4, 0.41};
  const double h = side / 2.0, low = 0.95, neck = height - 0.65, flare = 0.2, t = 0.004;  // 통은 low – neck, 그 위가 깔때기
  std::vector<SolidPart> parts;
  Pile shell, steel;
  const auto wall = [&](double a, double z0, double z1) {
    shell.add(rounded_box(t, h, (z1 - z0) / 2.0, 0.002, 1), h * std::cos(a), h * std::sin(a), (z0 + z1) / 2.0, a);
    parts.push_back(hidden(box(h * std::cos(a), h * std::sin(a), 0.012, h, z0, z1 - z0, paint, true, a)));
  };
  for (int k = 0; k < 4; ++k) {
    const double a = k * kPi / 2.0, c = std::cos(a), s = std::sin(a);
    wall(a, k == 0 ? low + 0.32 : low, neck);  // 앞은 아래가 열렸다
    // 깔때기 한 면: 위로 벌어진 사다리꼴
    const double tall = height - neck, tilt = std::atan2(flare, tall), slant = std::hypot(flare, tall), r = h + flare / 2.0, wide = h + flare;
    shell.add(warped(*grid_box(t, 1.0, slant / 2.0, 0.6), [=](Vec3f p) { return Vec3f{p[0], p[1] * (h + (wide - h) * (p[2] / slant + 0.5)), p[2]}; }), r * c, r * s, (neck + height) / 2.0, a, tilt);
    SolidPart lip = hidden(box(r * c, r * s, 0.012, h + flare / 2.0, neck, tall, paint, true, a));
    lip.pitch = tilt;
    parts.push_back(lip);
    shell.add(bar({(h + flare) * c - wide * s, (h + flare) * s + wide * c, height}, {(h + flare) * c + wide * s, (h + flare) * s - wide * c, height}, 0.02, 0.02, 0.003));
    for (const double z : {low + 0.36, neck - 0.02}) shell.add(bar({(h + 0.02) * c - h * s, (h + 0.02) * s + h * c, z}, {(h + 0.02) * c + h * s, (h + 0.02) * s - h * c, z}, 0.02, 0.025, 0.003));
    const int ribs = 2 + static_cast<int>(seed % 2U);
    for (int i = 0; i < ribs; ++i) {
      const double y = h * (2.0 * (i + 1) / (ribs + 1) - 1.0);
      shell.add(bar({(h + 0.018) * c - y * s, (h + 0.018) * s + y * c, low + 0.36}, {(h + 0.018) * c - y * s, (h + 0.018) * s + y * c, neck}, 0.015, 0.015, 0.002));
      for (const double z : {low + 0.45, neck - 0.1}) steel.add(bolt(0.007), (h + 0.034) * c - y * s, (h + 0.034) * s + y * c, z, a, kPi / 2.0);
    }
    // 다리와 밑판
    const double x = (k % 3 == 0 ? 1.0 : -1.0) * (h - 0.04), y = (k < 2 ? 1.0 : -1.0) * (h - 0.04);
    shell.add(bar({x, y, 0.012}, {x, y, neck}, 0.04, 0.04, 0.004)), steel.add(rounded_box(0.075, 0.075, 0.006, 0.002, 1), x, y, 0.006);
    for (const double d : {-0.055, 0.055}) steel.add(bolt(0.008), x + d, y + d, 0.012);
    parts.push_back(hidden(box(x, y, 0.04, 0.04, 0.0, low, paint)));
  }
  shell.add(warped(*grid_box(h + 0.1, h - 0.01, t, 0.7), [=](Vec3f p) { return Vec3f{p[0], p[1], p[2] - 0.12 * p[0] / h}; }), 0.1, 0, low + 0.1);  // 앞으로 기운 바닥
  SolidPart floor = hidden(box(0.1, 0, h + 0.1, h - 0.01, low + 0.09, 0.02, paint));
  floor.pitch = std::atan2(0.12, h);
  parts.push_back(floor);
  parts.push_back(shell.part(paint, {"metal_2", 0.9, 0.4, 1.0, 0.3})), parts.push_back(steel.part(bare, {"metal_2", 0.2, 0.5}));
  for (const double s : {-1.0, 1.0}) scuffs(parts, v, 14, -h + 0.05, h - 0.05, low + 0.02, neck, s * (h + t + 0.0005), {0.32, 0.3, 0.29});
  return parts;
}
}  // namespace srf_simulator
