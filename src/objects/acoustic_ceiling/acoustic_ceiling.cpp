#include "srf_simulator/objects/acoustic_ceiling/acoustic_ceiling.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/mesh/mesh_build.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

AcousticCeiling::AcousticCeiling(double width, double depth, double level, unsigned seed) : Solid(worn(make_parts(width, depth, level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

// seed 마다 타일 크기 (정사각 0.6 · 긴 0.6 × 1.2 · 작은 0.3 · 큰 0.9) 와 타일 짜임:
//   평평한 판 (이음매 없이 한 장씩 납작) · 가장자리가 내려온 타일 (두께 있는 상자, 이음매가 그늘진다)
std::vector<SolidPart> AcousticCeiling::make_parts(double width, double depth, double level, unsigned seed) {
  constexpr std::array<std::array<double, 2>, 4> kPitch{{{0.6, 0.6}, {0.6, 1.2}, {0.3, 0.3}, {0.9, 0.9}}};
  Variation v(seed);
  const auto& pitch = kPitch[static_cast<std::size_t>(v.pick(4))];
  const bool tegular = v.chance(0.5);
  // 방이 딱 맞게 나눈다 (가장자리 타일이 잘리지 않게 칸 수를 정하고 크기를 늘린다)
  const int nx = std::max(1, static_cast<int>(std::lround(width / pitch[0]))), ny = std::max(1, static_cast<int>(std::lround(depth / pitch[1])));
  const double dx = width / nx, dy = depth / ny;
  const float gap = tegular ? 0.012F : 0.0F;  // 가장자리 틈 (내려온 타일만)
  const float drop = tegular ? 0.02F : 0.0F;  // 내려온 깊이
  auto mesh = std::make_shared<Mesh>();
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i) {
      const float x0 = static_cast<float>(-width / 2.0 + i * dx) + gap, x1 = static_cast<float>(-width / 2.0 + (i + 1) * dx) - gap;
      const float y0 = static_cast<float>(-depth / 2.0 + j * dy) + gap, y1 = static_cast<float>(-depth / 2.0 + (j + 1) * dy) - gap;
      if (tegular) {
        add_box(*mesh, x0, x1, y0, y1, static_cast<float>(level) - drop, static_cast<float>(level));
      } else {
        add_quad(*mesh, {x0, y1, static_cast<float>(level)}, {x1, y1, static_cast<float>(level)}, {x1, y0, static_cast<float>(level)}, {x0, y0, static_cast<float>(level)},
                 {0, 0, -1});
      }
    }
  SolidPart tiles = mesh_part(mesh, 0, 0, 0, v.shade({1.0, 1.0, 1.0}, 0.03));
  tiles.overhead = true;
  std::vector<SolidPart> parts{tiles.with({"plaster_ceiling", 1.0})};
  if (v.chance(0.5)) {  // 가장자리 돌림띠: 벽 쪽 둘레에 흰 띠 (타일이 벽에 닿는 자리를 감춘다)
    const double bw = 0.04;
    parts.push_back(box(0, depth / 2.0 - bw / 2.0, width / 2.0, bw / 2.0, level - 0.03, 0.03, {0.95, 0.95, 0.94}, false, 0.0, true).rough(roughness::kPaint));
    parts.push_back(box(0, -depth / 2.0 + bw / 2.0, width / 2.0, bw / 2.0, level - 0.03, 0.03, {0.95, 0.95, 0.94}, false, 0.0, true).rough(roughness::kPaint));
    parts.push_back(box(width / 2.0 - bw / 2.0, 0, bw / 2.0, depth / 2.0, level - 0.03, 0.03, {0.95, 0.95, 0.94}, false, 0.0, true).rough(roughness::kPaint));
    parts.push_back(box(-width / 2.0 + bw / 2.0, 0, bw / 2.0, depth / 2.0, level - 0.03, 0.03, {0.95, 0.95, 0.94}, false, 0.0, true).rough(roughness::kPaint));
  }
  return parts;
}

}  // namespace srf_simulator
