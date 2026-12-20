#include "srf_simulator/objects/tower_block/tower_block.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

TowerBlock::TowerBlock(double width, double depth, double height, unsigned seed)
    : Solid(worn(make_parts(width, depth, height, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> TowerBlock::make_parts(double width, double depth, double height, unsigned seed) {
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0;
  std::vector<SolidPart> parts{box(0, 0, hx, hy, 0.0, height, v.shade({0.9, 0.9, 0.9}, 0.04)).with({"window_facade.png", 0.5, 0.05})};
  parts.push_back(box(0, 0, hx + 0.004, hy + 0.004, 0.0, 0.3, {0.25, 0.25, 0.28}, false).with({"concrete_3", 1.0, 0.05}));  // 1층 (어두운 받침)
  parts.push_back(box(0, 0, hx + 0.01, hy + 0.01, height - 0.02, 0.22, v.shade({0.7, 0.7, 0.72}, 0.03), false).with({"concrete_1", 1.0, 0.05}));  // 옥상 난간
  // 실외기 (옥상에 seed 로 한두 개)
  for (int i = 0, n = 1 + v.pick(2); i < n; ++i) {
    const double x = v.uniform(-hx + 0.2, hx - 0.2), y = v.uniform(-hy + 0.2, hy - 0.2);
    parts.push_back(box(x, y, 0.16, 0.12, height, 0.2, v.shade({0.8, 0.82, 0.84}, 0.05), false).with({"metal_1", 0.3, 0.4}));
  }
  return parts;
}

}  // namespace srf_simulator
