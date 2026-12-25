#include "srf_simulator/objects/fire_extinguisher/fire_extinguisher.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

FireExtinguisher::FireExtinguisher(unsigned seed) : Solid(make_parts(seed), 5.3) {}

std::vector<SolidPart> FireExtinguisher::make_parts(unsigned seed) {
  Variation v(seed);
  const double turn = v.uniform(-0.4, 0.4);
  const Color red = v.shade({0.66, 0.03, 0.025}, 0.06), black{0.05, 0.05, 0.05}, zinc{0.7, 0.71, 0.72};
  const Surface gloss{.texture = "", .gloss = 0.8, .roughness = 0.25}, rubber{"rubber", 0.1, 0.2};
  std::vector<SolidPart> parts;
  parts.push_back(mesh_part(lathe({{0.06, 0.004}, {0.07, 0.012}, {0.07, 0.34}, {0.066, 0.365}, {0.052, 0.388}, {0.03, 0.4}, {0.018, 0.404}}, 28), 0, 0, 0, red).with(gloss));
  parts.push_back(mesh_part(lathe({{0.0, 0.0}, {0.067, 0.0}, {0.073, 0.004}, {0.073, 0.022}, {0.07, 0.026}}, 28), 0, 0, 0, black).with(rubber));
  parts.push_back(mesh_part(wrapped_prism(0.0706, 0.0706, 0.15, 28), 0, 0, 0.14, {0.86, 0.86, 0.83}, turn).with({"label_extinguisher.png", 1.0, 0.4}).rough(0.4));
  Pile metal, dark;
  metal.add(lathe({{0.02, 0.4}, {0.02, 0.43}, {0.014, 0.435}, {0.0, 0.435}}, 16)).add(rounded_box(0.012, 0.012, 0.012, 0.003, 1), 0, 0, 0.44);
  metal.add(tube({{0.018, 0, 0.422}, {0.034, 0, 0.422}}, 0.013, 14));
  dark.add(rounded_box(0.055, 0.009, 0.004, 0.003, 1), -0.042, 0, 0.447, 0, -0.1).add(rounded_box(0.06, 0.009, 0.004, 0.003, 1), -0.048, 0, 0.466, 0, 0.2);
  dark.add(tube(bezier({0.0, 0.018, 0.425}, {0.0, 0.16, 0.44}, {0.0, 0.11, 0.25}, {0.0, 0.086, 0.12}, 16), 0.009, 10)).add(lathe({{0.009, 0.0}, {0.014, -0.05}, {0.0, -0.05}}, 12), 0, 0.086, 0.125);
  parts.push_back(metal.part(zinc, {"brushed_metal", 0.05, 0.6}).metal()), parts.push_back(dark.part(black, rubber));
  parts.push_back(hidden(cyl(0, 0, 0.072, 0.0, 0.39, red))), parts.push_back(hidden(box(-0.04, 0, 0.07, 0.02, 0.39, 0.1, black)));
  return parts;
}
}  // namespace srf_simulator
