#include "srf_simulator/objects/planter/planter.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Planter::Planter(double planter_radius, double planter_height, unsigned seed) : Solid(worn(make_parts(planter_radius, planter_height), seed, Wear::soft()), 6.0) {}

std::vector<SolidPart> Planter::make_parts(double planter_radius, double planter_height) {
  const double r = planter_radius, h = planter_height * 0.55;
  const Color clay{0.75, 0.40, 0.25};
  return {cyl(0, 0, r * 0.85, 0.0, h, clay).with({"plastic", 0.3, 0.15}),
          cyl(0, 0, r, h - 0.04, 0.05, clay, false).with({"plastic", 0.3, 0.2}),
          cyl(0, 0, r * 0.9, h, 0.012, {0.22, 0.15, 0.1}, false),
          sphere(0, 0, r * 1.1, h + r * 0.95, {0.45, 0.85, 0.4}).with({"leaves", 0.4, 0.05}),
          sphere(r * 0.6, r * 0.3, r * 0.75, h + r * 0.6, {0.4, 0.8, 0.35}, false).with({"leaves", 0.4, 0.05}),
          sphere(-r * 0.5, -r * 0.45, r * 0.7, h + r * 0.7, {0.5, 0.9, 0.4}, false).with({"leaves", 0.4, 0.05})};
}

}  // namespace srf_simulator
