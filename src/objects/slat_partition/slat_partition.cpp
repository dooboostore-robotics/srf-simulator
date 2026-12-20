#include "srf_simulator/objects/slat_partition/slat_partition.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

SlatPartition::SlatPartition(double length, double wall_height, unsigned seed)
    : Solid(worn(make_parts(length, wall_height, seed), seed, Wear::furniture()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> SlatPartition::make_parts(double length, double wall_height, unsigned seed) {
  constexpr double kPitch = 0.1, kSlat = 0.02, kRail = 0.04;
  Variation v(seed);
  const auto wood = v.material("wood", {1, 2, 3, 4});
  // 물리 몸은 판 하나 (살 사이 틈은 지나갈 수 없다 — 칸막이의 벽), 보이는 것은 살
  std::vector<SolidPart> parts{hidden(box(0, 0, length / 2.0, kSlat, 0.0, wall_height, {0.7, 0.5, 0.3}))};
  for (double x = -length / 2.0 + kPitch / 2.0; x < length / 2.0; x += kPitch) {
    const double jitter = v.uniform(-0.01, 0.01);
    parts.push_back(box(x + jitter, 0, kSlat / 2.0, kSlat, 0.0, wall_height, v.shade({0.55, 0.38, 0.22}, 0.05), false).with({wood, 0.6, 0.3}));
  }
  for (const double z : {0.0, wall_height - kRail}) {  // 위아래 가로대
    parts.push_back(box(0, 0, length / 2.0, kSlat + 0.004, z, kRail, v.shade({0.45, 0.3, 0.18}, 0.03), false).with({wood, 0.6, 0.3}));
  }
  return parts;
}

}  // namespace srf_simulator
