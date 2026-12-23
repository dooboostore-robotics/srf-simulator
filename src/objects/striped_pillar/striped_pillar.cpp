#include "srf_simulator/objects/striped_pillar/striped_pillar.hpp"

#include <algorithm>
#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

namespace {
const Color kRed{0.85, 0.16, 0.14}, kWhite{0.94, 0.94, 0.93};
}  // namespace

StripedPillar::StripedPillar(double radius, double height, unsigned seed)
    : Solid(worn(make_parts(radius, height, seed), seed, Wear::architecture()), 0.0) {}

std::vector<SolidPart> StripedPillar::make_parts(double radius, double height, unsigned seed) {
  Variation v(seed);
  const int kind = v.pick(4);
  const Color plinth_color{0.5, 0.5, 0.5};
  std::vector<SolidPart> parts;
  // 받침: 네모 기둥은 네모 받침, 나머지는 둥근 받침 (콘크리트)
  if (kind == 2) {
    parts.push_back(box(0, 0, radius + 0.012, radius + 0.012, 0.0, 0.03, plinth_color).with({v.material("concrete", {1, 2, 3}), 0.5, 0.0}));
  } else {
    parts.push_back(cyl(0, 0, radius + 0.012, 0.0, 0.03, plinth_color).with({v.material("concrete", {1, 2, 3}), 0.5, 0.0}));
  }
  const double top = height - 0.02;  // 뚜껑 자리
  if (kind == 0) {  // 둥근 기둥 · 줄무늬 그림
    parts.push_back(cyl(0, 0, radius, 0.0, height, v.shade({0.9, 0.9, 0.9}, 0.02)).with({"stripes_red.png", 0.25, 0.1}).rough(roughness::kPaint));
  } else if (kind == 1) {  // 띠를 따로 쌓는다: 빨강 · 흰 번갈아, 띠 높이는 seed 로
    double z = 0.0;
    for (int i = 0; z < height; ++i) {
      const double band = std::min(height - z, height * v.uniform(0.07, 0.16));
      parts.push_back(cyl(0, 0, radius, z, band + 0.002, i % 2 == 0 ? kRed : kWhite).rough(roughness::kPaint));
      z += band;
    }
  } else if (kind == 2) {  // 네모 기둥: 그림 (줄무늬) 이 네 면에
    parts.push_back(box(0, 0, radius, radius, 0.0, height, v.shade({0.9, 0.9, 0.9}, 0.02)).with({"stripes_red.png", 0.25, 0.1}).rough(roughness::kPaint));
  } else {  // 둥근 기둥 + 돔 지붕 (아래는 줄무늬)
    parts.push_back(cyl(0, 0, radius, 0.0, height, v.shade({0.9, 0.9, 0.9}, 0.02)).with({"stripes_red.png", 0.25, 0.1}).rough(roughness::kPaint));
    std::vector<Vec2f> dome{{radius + 0.004, top}, {radius + 0.004, height}};
    for (int i = 1; i <= 6; ++i) {
      const double a = 1.5707963267948966 * i / 6.0;
      dome.push_back({(radius + 0.004) * std::cos(a), height + 0.04 * std::sin(a) + 0.0});
    }
    parts.push_back(mesh_part(lathe(dome, 32), 0, 0, 0, {0.5, 0.5, 0.5}).with({v.material("metal", {2, 3, 4}), 0.3, 0.5}).metal());
  }
  if (kind != 3) {  // 뚜껑 (금속 판): 꼭대기 위에 얇게
    parts.push_back(cyl(0, 0, radius + 0.004, top, 0.02, {0.6, 0.6, 0.6}, false).with({v.material("metal", {2, 3, 4}), 0.3, 0.5}).metal());
  }
  return parts;
}

}  // namespace srf_simulator
