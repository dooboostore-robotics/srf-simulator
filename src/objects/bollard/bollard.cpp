#include "srf_simulator/objects/bollard/bollard.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

Bollard::Bollard(double radius, double height, unsigned seed) : Solid(make_parts(radius, height, seed), 0.0) {}

std::vector<SolidPart> Bollard::make_parts(double radius, double height, unsigned seed) {
  Variation v(seed);
  const Color paint = v.shade({0.78, 0.55, 0.04}, 0.06), black{0.05, 0.05, 0.05}, bare{0.36, 0.34, 0.32};
  const double lean = v.chance(0.4) ? v.uniform(0.01, 0.035) : 0.0, way = v.uniform(0.0, 6.28), dent = v.uniform(0.2, 0.5) * height;
  const auto hit = [=](Vec3f p) {  // 받혀서 기울고 눌린 자리
    const double k = 1.0 - 0.1 * std::exp(-std::pow((p[2] - dent) / 0.06, 2.0)) * std::max(0.0, std::cos(std::atan2(p[1], p[0]) - way));
    return Vec3f{p[0] * k + lean * p[2] * std::cos(way), p[1] * k + lean * p[2] * std::sin(way), p[2]};
  };
  const auto pipe = [&](double r, double z0, double z1, bool cap) {
    std::vector<Vec2f> side;
    for (int i = 0; i <= 10; ++i) side.push_back({r, z0 + (z1 - z0) * i / 10.0});
    if (cap) for (int i = 1; i <= 4; ++i) side.push_back({r * std::cos(kPi / 8.0 * i), z1 + 0.4 * r * std::sin(kPi / 8.0 * i)});
    return warped(*lathe(side, 24), hit);
  };
  std::vector<SolidPart> parts;
  parts.push_back(mesh_part(pipe(radius, 0.01, height - 0.4 * radius, true), 0, 0, 0, paint).with({"metal_2", 0.5, 0.45, 1.0, 0.3}));
  Pile bands, steel;
  for (const double z : {0.62, 0.8}) bands.add(pipe(radius + 0.001, z * height, z * height + 0.07, false));
  parts.push_back(bands.part(black, {"plastic_1", 0.2, 0.3}));
  steel.add(rounded_box(0.1, 0.1, 0.005, 0.002, 1), 0, 0, 0.005);
  for (const double x : {-0.075, 0.075}) for (const double y : {-0.075, 0.075}) steel.add(bolt(0.01), x, y, 0.01);
  parts.push_back(steel.part(bare, {"metal_2", 0.3, 0.3}));
  parts.push_back(hidden(cyl(lean * height / 2.0 * std::cos(way), lean * height / 2.0 * std::sin(way), radius, 0.0, height, paint)));
  return parts;
}
}  // namespace srf_simulator
