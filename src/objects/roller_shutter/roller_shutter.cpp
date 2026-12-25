#include "srf_simulator/objects/roller_shutter/roller_shutter.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

RollerShutter::RollerShutter(double width, double height, double open, unsigned seed) : Solid(make_parts(width, height, open, seed), 0.0) {}

std::vector<SolidPart> RollerShutter::make_parts(double width, double height, double open, unsigned seed) {
  Variation v(seed);
  const Color slat = v.shade({0.52, 0.54, 0.56}, 0.06), dark{0.2, 0.2, 0.21};
  const double hw = width / 2.0, from = height * std::clamp(open, 0.0, 0.95), bent = v.uniform(0.2, 0.5) * height, where = v.uniform(-0.5, 0.5) * hw;
  std::vector<SolidPart> parts;
  Mesh curtain;
  const int slats = static_cast<int>((height - from - 0.08) / 0.08);
  for (int i = 0; i < slats; ++i) {  // 살 하나: 옆에서 보면 얕은 활. 가운데가 받혀 들어간 곳이 있다
    const double z0 = from + 0.08 + i * 0.08;
    const double push = 0.03 * std::exp(-std::pow((z0 - bent) / 0.12, 2.0));
    const auto line = [&](double y) { return -push * std::exp(-std::pow((y - where) / 0.35, 2.0)); };
    Mesh one = *sweep({{line(-hw), -hw, z0}, {line(where - 0.4), where - 0.4, z0}, {line(where), where, z0}, {line(where + 0.4), where + 0.4, z0}, {line(hw), hw, z0}}, {{0.0, 0.0}, {0.0, 0.079}, {-0.012, 0.066}, {-0.017, 0.04}, {-0.012, 0.013}}, {0, 0, 1}, false);
    curtain.append(one);
  }
  smooth_normals(curtain, 0.5);
  parts.push_back(mesh_part(std::make_shared<const Mesh>(std::move(curtain)), 0.02, 0, 0, slat).with({"metal_2", 0.8, 0.45, 1.0, 0.3}));
  Pile frame, steel;
  frame.add(rounded_box(0.02, hw, 0.04, 0.004, 1), 0.03, 0, from + 0.04);
  frame.add(rounded_box(0.17, hw + 0.13, 0.17, 0.01, 1), 0.17, 0, height + 0.17);
  for (const double s : {-1.0, 1.0}) {
    frame.add(rounded_box(0.045, 0.012, height / 2.0, 0.003, 1), 0.045, s * (hw + 0.012), height / 2.0);
    for (double z = 0.3; z < height; z += 0.8) steel.add(bolt(0.008), 0.09, s * (hw + 0.012), z, 0, kPi / 2.0);
    parts.push_back(box(0.045, s * (hw + 0.075), 0.045, 0.05, 0.0, height, {0.95, 0.95, 0.95}).with({"hazard.png", 0.4, 0.3}).rough(0.45));
  }
  steel.add(tube({{0.05, -0.12, from + 0.09}, {0.09, -0.12, from + 0.09}, {0.09, 0.12, from + 0.09}, {0.05, 0.12, from + 0.09}}, 0.008, 8));
  parts.push_back(frame.part(dark, {"metal_2", 0.6, 0.35})), parts.push_back(steel.part({0.6, 0.61, 0.62}, {"metal_2", 0.2, 0.6}));
  parts.push_back(hidden(box(0.025, 0, 0.022, hw, from, height - from, slat)));
  parts.push_back(hidden(box(0.17, 0, 0.17, hw + 0.13, height, 0.34, slat)));
  return parts;
}
}  // namespace srf_simulator
