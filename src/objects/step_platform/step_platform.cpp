#include "srf_simulator/objects/step_platform/step_platform.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


StepPlatform::StepPlatform(double width, double depth, double height, unsigned seed) : Solid(worn(make_parts(width, depth, height, seed), seed, Wear::architecture()), 0) {}

std::vector<SolidPart> StepPlatform::make_parts(double width, double depth, double height, unsigned seed) {
  Variation v(seed);
  const Color carpet = v.shade({0.72, 0.7, 0.68}, 0.05), nosing{0.35, 0.35, 0.36};
  const Surface rug{v.material("carpet", {1, 2, 3, 4}), 0.8, 0.05};
  std::vector<SolidPart> parts;
  const auto slab = [&](double y, double half_d, double top) {
    parts.push_back(mesh_part(srf_simulator::rounded_box(width / 2.0, half_d, top / 2.0, 0.02, 3), 0, y, top / 2.0, carpet).with(rug));
    parts.push_back(hidden(box(0, y, width / 2.0, half_d, 0.0, top, carpet)));
    // 계단 코 (앞 모서리 금속 띠)
    parts.push_back(mesh_part(srf_simulator::sweep({{-width / 2.0 + 0.02, y - half_d, top - 0.006}, {width / 2.0 - 0.02, y - half_d, top - 0.006}},
                                                   srf_simulator::rounded_rect_section(0.012, 0.008, 0.005, 2), {0, 0, 1}),
                              0, 0, 0, nosing)
                        .with({"brushed_metal", 0.2, 0.6}));
  };
  slab(0.0, depth / 2.0, height);
  slab(-depth / 2.0 - 0.3, 0.3, height * 0.66);
  slab(-depth / 2.0 - 0.6, 0.3, height * 0.33);
  // 깨진 모서리: 계단 코가 떨어져 나가 속이 드러난 자리 (어두운 회색 덩이)
  for (int i = 0, n = 1 + v.pick(2); i < n; ++i) {
    const double x = v.uniform(-width / 2.0 + 0.3, width / 2.0 - 0.3);
    const bool low = v.chance(0.5);
    const double y = low ? -depth / 2.0 - 0.9 : -depth / 2.0 - 0.6, top = low ? height * 0.33 : height * 0.66;
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(v.uniform(0.04, 0.09), 0.025, 0.02, 0.008, 2), 0.006, seed * 5U + static_cast<unsigned>(i)),
                              x, y + 0.012, top - 0.012, {0.45, 0.44, 0.42})
                        .with({"gravel", 0.2, 0.05}));
  }
  // 닳은 자리 (자주 밟는 곳): 카펫보다 어둡고 매끈한 얇은 판
  parts.push_back(box(v.uniform(-width / 4.0, width / 4.0), -depth / 2.0 - 0.45, v.uniform(0.3, 0.6), 0.5, height * 0.66 + 0.0005, 0.0006, {0.55, 0.53, 0.5}, false)
                      .with({"carpet", 0.8, 0.15}));
  return parts;
}

}  // namespace srf_simulator
