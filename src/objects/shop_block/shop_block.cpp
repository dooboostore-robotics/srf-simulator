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
  const int kind = v.pick(4);
  const bool two_storey = kind == 1, closed = kind == 2, plain_awning = kind == 3;
  std::vector<SolidPart> parts{box(0, 0, hx, hy, 0.0, height, v.shade({0.82, 0.8, 0.76}, 0.05)).with({v.material("concrete", {1, 2, 3}), 1.0, 0.05})};
  const double ground = two_storey ? 0.55 * height : height * 0.7;  // 아래층 (가게) 높이
  if (closed) {
    // 셔터: 앞 (+y) 아래층을 덮는 금속 판 (그림 metal_1 · 칠한 색)
    parts.push_back(box(0, hy + 0.004, hx - 0.12, 0.008, 0.02, ground, v.shade({0.6, 0.62, 0.66}, 0.05), false).with({"metal_1", 0.5, 0.6}));
  } else {
    // 진열창: 앞 (+y) 아래쪽의 유리 (짙은 파랑 · 광택)
    parts.push_back(box(0, hy + 0.004, hx - 0.12, 0.01, 0.06, ground - 0.1, v.shade({0.25, 0.35, 0.45}, 0.05), false).with({"plastic_4", 0.5, 0.9}).rough(roughness::kGlass));
  }
  if (two_storey) {  // 위층 창 셋
    for (const double x : {-0.5 * hx, 0.0, 0.5 * hx}) {
      parts.push_back(box(x, hy + 0.004, 0.12, 0.01, height * 0.6, height * 0.25, v.shade({0.25, 0.35, 0.45}, 0.05), false).with({"plastic_4", 0.5, 0.9}).rough(roughness::kGlass));
    }
  }
  // 차양: 줄무늬 (빨강 · 흰) 또는 무늬 없는 한 색 — 진열창 위로 나온다
  if (!closed) {
    if (plain_awning) {
      parts.push_back(box(0, hy + 0.12, hx, 0.12, ground, 0.02, v.shade({0.2, 0.45, 0.4}, 0.05), false).with({"plastic_1", 0.2, 0.2}));
    } else {
      parts.push_back(box(0, hy + 0.12, hx, 0.12, ground, 0.02, {1.0, 1.0, 1.0}, false).with({"stripes_red.png", 0.1, 0.05}).rough(roughness::kFabric));
    }
  }
  // 간판: 옥상 쪽 판 (색 · 모양은 seed 로: 판 · 글자 덩이 셋 · 발광 상자)
  const double pick = v.uniform(0.0, 1.0);
  const Color sign = pick < 0.33 ? Color{0.8, 0.2, 0.2} : pick < 0.66 ? Color{0.15, 0.55, 0.55} : Color{0.95, 0.75, 0.2};
  const int sign_style = v.pick(3);
  if (sign_style == 0) {
    parts.push_back(box(0, hy + 0.006, hx * 0.7, 0.008, height - 0.16, 0.12, sign, false).with({"plastic_2", 0.3, 0.4}));
  } else if (sign_style == 1) {  // 글자 덩이 셋
    for (int i = 0; i < 3; ++i) {
      const double x = (i - 1) * 0.22 * hx;
      parts.push_back(box(x, hy + 0.006, 0.07, 0.008, height - 0.14, 0.1, sign, false).with({"plastic_2", 0.3, 0.4}));
    }
  } else {  // 발광 상자 (옥상 쪽 얇은 상자 · 빛남)
    SolidPart lightbox = box(0, hy + 0.01, hx * 0.6, 0.02, height - 0.12, 0.1, sign, false).with({"plastic_1", 0.2, 0.6});
    lightbox.emission = 0.5;
    parts.push_back(lightbox);
  }
  if (kind == 3) {  // 옥상 실외기 (왼쪽 가장자리)
    parts.push_back(box(-hx * 0.5, -hy * 0.3, 0.14, 0.1, height, 0.16, v.shade({0.8, 0.82, 0.84}, 0.05), false).with({"metal_1", 0.3, 0.4}));
  }
  return parts;
}

}  // namespace srf_simulator
