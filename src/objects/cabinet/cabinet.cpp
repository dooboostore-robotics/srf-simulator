#include "srf_simulator/objects/cabinet/cabinet.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Cabinet::Cabinet(double width, double depth, double cabinet_height, unsigned seed) : Solid(worn(make_parts(width, depth, cabinet_height), seed, Wear::furniture()), 50.0) {}

std::vector<SolidPart> Cabinet::make_parts(double width, double depth, double cabinet_height) {
  const double hx = width / 2.0, hy = depth / 2.0;
  const Color steel{0.78, 0.80, 0.82};
  std::vector<SolidPart> parts{box(0, 0, hx, hy, 0.0, cabinet_height, steel).with({"brushed_metal", 0.5, 0.45}),
                               box(0, 0, hx + 0.005, hy + 0.005, cabinet_height - 0.01, 0.012, {0.65, 0.67, 0.7}, false).with({"brushed_metal", 0.5, 0.6})};
  constexpr int kDrawers = 3;
  const double drawer = (cabinet_height - 0.06) / kDrawers;
  for (int i = 0; i < kDrawers; ++i) {
    const double z = 0.04 + i * drawer;
    parts.push_back(box(hx + 0.006, 0, 0.006, hy - 0.03, z + 0.006, drawer - 0.012, {0.84, 0.85, 0.87}, false).with({"brushed_metal", 0.4, 0.5}));
    parts.push_back(lying(SolidShape::Capsule, hx + 0.03, 0, z + drawer * 0.72, 0.008, hy * 0.6, 1.5707963267948966, {0.25, 0.25, 0.27}, false).with({"plastic_1", 0.3, 0.8}));
    parts.push_back(box(hx + 0.013, 0, 0.002, 0.05, z + drawer * 0.5, 0.03, {0.95, 0.95, 0.92}, false));
  }
  return parts;
}

}  // namespace srf_simulator
