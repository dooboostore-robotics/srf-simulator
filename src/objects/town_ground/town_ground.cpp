#include "srf_simulator/objects/town_ground/town_ground.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

TownGround::TownGround(double width, double depth, unsigned seed) : Solid(make_parts(width, depth, seed), 0.0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> TownGround::make_parts(double width, double depth, unsigned seed) {
  Variation v(seed);
  // 그림 한 장이 판 한 변 (그림 크기 = width). 판 윗면 3 mm
  std::vector<SolidPart> parts{box(0, 0, width / 2.0, depth / 2.0, -0.04, 0.043, v.shade({1.0, 1.0, 1.0}, 0.01), false).with({"town_ground.png", width, 0.0})};
  // 길 밖 (|x|, |y| 가 1.5 ~ 5.5 m 인 네 자리) 에 얼룩: 웅덩이 (젖은 검은 판 · 광택) · 맨홀 뚜껑 (금속 그림). 바닥 위 3 mm 에 얇게
  const auto spot = [&v, width]() {
    const double limit = std::min(5.5, width / 2.0 - 0.5);
    return std::pair<double, double>{v.uniform(1.5, limit) * (v.pick(2) ? 1.0 : -1.0), v.uniform(1.5, limit) * (v.pick(2) ? 1.0 : -1.0)};
  };
  for (int i = 0, n = v.pick(4); i < n; ++i) {
    const auto [x, y] = spot();
    parts.push_back(cyl(x, y, v.uniform(0.25, 0.45), 0.003, 0.002, v.shade({0.18, 0.2, 0.24}, 0.03), false).with(Surface{"", 1.0, 1.0}));
  }
  for (int i = 0, n = v.pick(3); i < n; ++i) {
    const auto [x, y] = spot();
    parts.push_back(cyl(x, y, 0.3, 0.003, 0.003, {0.4, 0.4, 0.42}, false).with({"metal_1", 0.6, 0.5}));
  }
  return parts;
}

}  // namespace srf_simulator
