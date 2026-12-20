#include "srf_simulator/objects/ceiling_grid/ceiling_grid.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

CeilingGrid::CeilingGrid(double width, double depth, double level, unsigned seed) : Solid(worn(make_parts(width, depth, level), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> CeilingGrid::make_parts(double width, double depth, double level) {
  constexpr double kTile = 0.6;
  std::vector<SolidPart> parts;
  for (double x = -width / 2.0 + kTile; x < width / 2.0; x += kTile) parts.push_back(box(x, 0, 0.006, depth / 2.0, level - 0.004, 0.004, {0.86, 0.86, 0.84}, false, 0.0, true).with({"plastic_3", 0.3, 0.3}));
  for (double y = -depth / 2.0 + kTile; y < depth / 2.0; y += kTile) parts.push_back(box(0, y, width / 2.0, 0.006, level - 0.004, 0.004, {0.86, 0.86, 0.84}, false, 0.0, true).with({"plastic_3", 0.3, 0.3}));
  return parts;
}

}  // namespace srf_simulator
