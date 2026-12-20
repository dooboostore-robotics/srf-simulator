#include "srf_simulator/objects/slat_partition/slat_partition.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

SlatPartition::SlatPartition(double length, double wall_height, unsigned seed)
    : Solid(worn(make_parts(length, wall_height, seed), seed, Wear::furniture()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

// seed 로 정하는 것: 살 방향 (세로 · 가로 · 격자) · 살 간격 (6 · 10 · 14 cm) · 살 폭 (2 · 4 cm) · 위아래 가로대 유무
// 물리 몸은 판 하나 (살 사이 틈은 지나갈 수 없다 — 칸막이의 벽), 보이는 것은 살
std::vector<SolidPart> SlatPartition::make_parts(double length, double wall_height, unsigned seed) {
  constexpr double kSlat = 0.02, kRail = 0.04;  // kSlat: 살 두께의 반 (깊이 방향)
  Variation v(seed);
  const int orient = v.pick(3);  // 0 세로 살 · 1 가로 살 · 2 격자 (세로 · 가로 둘 다)
  const double pitch = std::array<double, 3>{0.06, 0.1, 0.14}[static_cast<std::size_t>(v.pick(3))];
  const double half_width = v.chance(0.5) ? 0.012 : 0.02;  // 살 폭의 반
  const bool rails = v.chance(0.6);
  const auto wood = v.material("wood", {1, 2, 3, 4});
  std::vector<SolidPart> parts{hidden(box(0, 0, length / 2.0, kSlat, 0.0, wall_height, {0.7, 0.5, 0.3}))};
  if (orient != 1) {  // 세로 살
    for (double x = -length / 2.0 + pitch / 2.0; x < length / 2.0; x += pitch) {
      const double jitter = v.uniform(-0.01, 0.01);
      parts.push_back(box(x + jitter, 0, half_width, kSlat, 0.0, wall_height, v.shade({0.55, 0.38, 0.22}, 0.05), false).with({wood, 0.6, 0.3}));
    }
  }
  if (orient != 0) {  // 가로 살 (세로 방향으로 pitch 마다, 살 높이는 간격의 0.6)
    const double slat_h = pitch * 0.6;
    for (double z = pitch / 2.0; z + slat_h < wall_height - kRail; z += pitch) {
      const double jitter = v.uniform(-0.01, 0.01);
      parts.push_back(box(0, 0, length / 2.0, kSlat, z + jitter, slat_h, v.shade({0.55, 0.38, 0.22}, 0.05), false).with({wood, 0.6, 0.3}));
    }
  }
  if (rails) {  // 위아래 가로대
    for (const double z : {0.0, wall_height - kRail}) {
      parts.push_back(box(0, 0, length / 2.0, kSlat + 0.004, z, kRail, v.shade({0.45, 0.3, 0.18}, 0.03), false).with({wood, 0.6, 0.3}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
