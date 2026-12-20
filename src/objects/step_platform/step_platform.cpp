#include "srf_simulator/objects/step_platform/step_platform.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

StepPlatform::StepPlatform(double width, double depth, double height, unsigned seed) : Solid(worn(make_parts(width, depth, height, seed), seed, Wear::architecture()), 0) {}

// seed 로 정하는 것: 앞 계단 단수 (1 · 2 · 3 단, 모두 0.3 m 씩 앞으로) · 계단 코 (금속 띠 · 없음) · 뒤 난간 (있음 · 없음) · 바닥 (카펫 · 나무 · 타일)
// 발자국은 width × depth 안: 계단 단은 앞쪽 (−y) 으로 0.3 m 씩 깊이 안에 들어가고, 윗면이 그만큼 줄어든다
std::vector<SolidPart> StepPlatform::make_parts(double width, double depth, double height, unsigned seed) {
  Variation v(seed);
  const int extra = v.pick(3);  // 추가 단 수 (0 · 1 · 2) — 단 높이는 등분
  const bool nosing = v.chance(0.6), rail = v.chance(0.5);
  const int floor = v.pick(3);  // 0 카펫 · 1 나무 · 2 타일
  const Color carpet = v.shade({0.72, 0.7, 0.68}, 0.05), nosing_color{0.35, 0.35, 0.36};
  const Surface rug = floor == 0   ? Surface{v.material("carpet", {1, 2, 3, 4}), 0.8, 0.05}
                      : floor == 1 ? Surface{v.material("wood", {1, 2, 3, 4}), 1.0, 0.3}
                                   : Surface{"tile_floor.png", 0.6, 0.3};
  const Color top_color = floor == 1 ? v.shade({0.75, 0.6, 0.45}, 0.04) : floor == 2 ? Color{0.9, 0.9, 0.88} : carpet;
  const auto tier_top = [&](int i) { return height * (1.0 - (i + 1.0) / (extra + 1.0)); };  // 0 번 단이 가장 높다
  std::vector<SolidPart> parts;
  const auto slab = [&](double y, double half_d, double top) {
    parts.push_back(mesh_part(srf_simulator::rounded_box(width / 2.0, half_d, top / 2.0, 0.02, 3), 0, y, top / 2.0, top_color).with(rug));
    parts.push_back(hidden(box(0, y, width / 2.0, half_d, 0.0, top, top_color)));
    if (nosing) {  // 계단 코 (앞 모서리 금속 띠)
      parts.push_back(mesh_part(srf_simulator::sweep({{-width / 2.0 + 0.02, y - half_d, top - 0.006}, {width / 2.0 - 0.02, y - half_d, top - 0.006}},
                                                     srf_simulator::rounded_rect_section(0.012, 0.008, 0.005, 2), {0, 0, 1}),
                                0, 0, 0, nosing_color)
                          .with({"brushed_metal", 0.2, 0.6}));
    }
  };
  slab(0.15 * extra, (depth - 0.3 * extra) / 2.0, height);
  for (int i = 0; i < extra; ++i) slab(-depth / 2.0 + 0.3 * (extra - i) - 0.15, 0.15, tier_top(i));
  // 깨진 모서리: 계단 코가 떨어져 나가 속이 드러난 자리 (어두운 회색 덩이) — 단 앞쪽 (추가 단이 없으면 윗면 앞 모서리)
  for (int i = 0, n = 1 + v.pick(2); i < n; ++i) {
    const double x = v.uniform(-width / 2.0 + 0.3, width / 2.0 - 0.3);
    const int tier = extra == 0 ? -1 : v.pick(extra);
    const double y = tier < 0 ? -depth / 2.0 + 0.3 * extra : -depth / 2.0 + 0.3 * (extra - tier - 1);  // 단의 앞 모서리
    const double top = tier < 0 ? height : tier_top(tier);
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(v.uniform(0.04, 0.09), 0.025, 0.02, 0.008, 2), 0.006, seed * 5U + static_cast<unsigned>(i)),
                              x, y + 0.012, top - 0.012, {0.45, 0.44, 0.42})
                        .with({"gravel", 0.2, 0.05}));
  }
  // 닳은 자리 (자주 밟는 곳): 바닥보다 어둡고 매끈한 얇은 판 — 첫 단 (없으면 윗면)
  const double worn_y = extra == 0 ? 0.0 : -depth / 2.0 + 0.3 * (extra - 1) + 0.15, worn_top = extra == 0 ? height : tier_top(0);
  parts.push_back(box(v.uniform(-width / 4.0, width / 4.0), worn_y, v.uniform(0.3, 0.6), 0.1, worn_top + 0.0005, 0.0006, {0.55, 0.53, 0.5}, false)
                      .with({"carpet", 0.8, 0.15}));
  if (rail) {  // 뒤 난간: 양끝 기둥 + 위 가로대 (뒤쪽 가장자리 안쪽, 발자국 안)
    for (const double s : {-1.0, 1.0}) {
      parts.push_back(cyl(s * (width / 2.0 - 0.1), depth / 2.0 - 0.1, 0.02, height, 0.9, {0.8, 0.8, 0.82}).with({"brushed_metal", 0.4, 0.7}));
    }
    parts.push_back(lying(SolidShape::Cylinder, 0, depth / 2.0 - 0.1, height + 0.9, 0.02, width - 0.2, 0.0, {0.8, 0.8, 0.82}).with({"brushed_metal", 0.4, 0.7}));
  }
  return parts;
}

}  // namespace srf_simulator
