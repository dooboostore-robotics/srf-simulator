#include "srf_simulator/objects/table/table.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Table::Table(double width, double depth, unsigned seed) : Solid(worn(make_parts(width, depth), seed, Wear::furniture()), 45.0) {}

std::vector<SolidPart> Table::make_parts(double width, double depth) {
  const double hx = width / 2.0, hy = depth / 2.0;
  const Color walnut{0.62, 0.42, 0.28}, steel{0.75, 0.77, 0.8};
  std::vector<SolidPart> parts{box(0, 0, hx - 0.02, hy - 0.02, 0.71, 0.04, walnut).with({"wood", 1.2, 0.45})};
  for (const double sy : {-1.0, 1.0}) parts.push_back(lying(SolidShape::Capsule, 0, sy * (hy - 0.02), 0.73, 0.02, width - 0.04, 0.0, walnut).with({"wood", 1.2, 0.45}));
  for (const double sx : {-1.0, 1.0}) parts.push_back(lying(SolidShape::Capsule, sx * (hx - 0.02), 0, 0.73, 0.02, depth - 0.04, 1.5707963267948966, walnut).with({"wood", 1.2, 0.45}));
  for (const double sx : {-1.0, 1.0}) {
    const double x = sx * (hx - 0.35);
    parts.push_back(box(x, 0, 0.04, hy * 0.7, 0.0, 0.03, steel).with({"brushed_metal", 0.4, 0.7}));
    parts.push_back(box(x, 0, 0.03, 0.05, 0.03, 0.68, steel).with({"brushed_metal", 0.4, 0.7}));
    parts.push_back(box(x, 0, 0.03, hy * 0.6, 0.68, 0.03, steel).with({"brushed_metal", 0.4, 0.7}));
  }
  return parts;
}

}  // namespace srf_simulator
