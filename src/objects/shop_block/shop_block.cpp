#include "srf_simulator/objects/shop_block/shop_block.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

ShopBlock::ShopBlock(double width, double depth, double height, unsigned seed)
    : Solid(worn(make_parts(width, depth, height, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> ShopBlock::make_parts(double width, double depth, double height, unsigned seed) {
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0;
  std::vector<SolidPart> parts{box(0, 0, hx, hy, 0.0, height, v.shade({0.82, 0.8, 0.76}, 0.05)).with({v.material("concrete", {1, 2, 3}), 1.0, 0.05})};
  // 진열창: 앞 (+y) 아래쪽의 유리 (짙은 파랑 · 광택)
  parts.push_back(box(0, hy + 0.004, hx - 0.12, 0.01, 0.06, height * 0.5, v.shade({0.25, 0.35, 0.45}, 0.05), false).with({"plastic_4", 0.5, 0.9}));
  // 차양: 빨강 · 흰 줄무늬 천 (진열창 위로 나온다)
  parts.push_back(box(0, hy + 0.12, hx, 0.12, height * 0.6, 0.02, {1.0, 1.0, 1.0}, false).with({"stripes_red.png", 0.1, 0.05}));
  // 간판: 옥상 쪽 판 (색은 seed 로 — 빨강 · 청록 · 노랑 중에서)
  const double pick = v.uniform(0.0, 1.0);
  const Color sign = pick < 0.33 ? Color{0.8, 0.2, 0.2} : pick < 0.66 ? Color{0.15, 0.55, 0.55} : Color{0.95, 0.75, 0.2};
  parts.push_back(box(0, hy + 0.006, hx * 0.7, 0.008, height - 0.16, 0.12, sign, false).with({"plastic_2", 0.3, 0.4}));
  return parts;
}

}  // namespace srf_simulator
