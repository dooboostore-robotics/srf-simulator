#include "srf_simulator/objects/floor_damage/floor_damage.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <algorithm>
#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


FloorDamage::FloorDamage(double size, unsigned seed) : Solid(worn(make_parts(size, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> FloorDamage::make_parts(double size, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kFloor = 0.003;
  Variation v(seed);
  std::vector<SolidPart> parts;
  const double angle = v.uniform(0.0, kPi);
  const double w = v.jitter(size * 0.6, 0.3), h = v.jitter(size * 0.35, 0.3);
  // 마루가 빠진 자리: 드러난 콘크리트 밑바닥 (울퉁불퉁). 모양 · 크기 seed 마다: 네모 · 둥근 구멍
  if (v.chance(0.4)) {
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::lathe({{0.0, 0.0}, {w * 0.5, 0.0}, {w * 0.5, 0.0015}, {0.0, 0.0015}}, 20), 0.004, seed), 0, 0, kFloor - 0.0005,
                              {0.62, 0.6, 0.57})
                        .with({v.material("concrete", {1, 2}), 0.5, 0.05}));
  } else {
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(w / 2.0, h / 2.0, 0.0015, 0.001, 2), 0.004, seed), 0, 0, kFloor - 0.0005,
                              {0.62, 0.6, 0.57}, angle)
                        .with({v.material("concrete", {1, 2}), 0.5, 0.05}));
  }
  // 갈라진 금: 구멍 가장자리에서 바깥으로 뻗는 가는 줄 (있는 것 · 없는 것)
  for (int i = 0, n = v.chance(0.5) ? 2 + v.pick(4) : 0; i < n; ++i) {
    const double a = v.uniform(0.0, 2.0 * kPi), start = w * 0.5, len = std::min(v.uniform(0.12, 0.3) * size, std::max(0.05, size - start));  // 금은 크기 안에서 끝난다
    const double cx = (start + len * 0.5) * std::cos(a), cy = (start + len * 0.5) * std::sin(a);
    parts.push_back(box(cx, cy, len * 0.5, 0.0015, kFloor + 0.0002, 0.0004, {0.3, 0.28, 0.26}, false, a).rough(roughness::kWood));
  }
  // 들뜨고 틀어진 마루 판 몇 장 (한쪽이 들려 기울었다)
  const int boards = 2 + v.pick(4);
  for (int i = 0; i < boards; ++i) {
    const double along = v.uniform(-w / 2.0, w / 2.0), across = v.uniform(-h / 2.0, h / 2.0);
    const double x = along * std::cos(angle) - across * std::sin(angle), y = along * std::sin(angle) + across * std::cos(angle);
    SolidPart board = box(x, y, v.jitter(0.16, 0.4), 0.035, kFloor + v.uniform(0.0, 0.008), 0.007, {0.9, 0.6, 0.5}, false, angle + v.uniform(-0.6, 0.6));
    board.pitch = v.uniform(-0.06, 0.06);  // 들뜬 판: 살짝만 기운다 (마루 위에 떠 보이지 않게)
    parts.push_back(board.with({"parquet", 1.6, 0.25}));
  }
  // 깨진 조각 몇 개
  for (int i = 0, n = 2 + v.pick(5); i < n; ++i) {
    const double r = v.uniform(0.0, size * 0.6), a = v.uniform(0.0, 2.0 * kPi);
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(v.uniform(0.008, 0.025), v.uniform(0.005, 0.012), 0.004, 0.002, 1), 0.003,
                                                     seed * 7U + static_cast<unsigned>(i)),
                              r * std::cos(a), r * std::sin(a), kFloor + 0.004, {0.85, 0.55, 0.45}, v.uniform(0.0, 2.0 * kPi))
                        .with({"parquet", 0.5, 0.2}));
  }
  // 긁힌 자국 (가구를 끈 자리): 얇고 긴 어두운 줄
  for (int i = 0, n = 2 + v.pick(4); i < n; ++i) {
    const double half = v.uniform(0.1, 0.35), r = v.uniform(0.2, std::max(0.25, size - half)), a = v.uniform(0.0, 2.0 * kPi);  // 긁힘도 바닥 크기 안에 든다
    parts.push_back(box(r * std::cos(a), r * std::sin(a), half, 0.0025, kFloor + 0.0003, 0.0004, {0.25, 0.14, 0.1}, false, angle + v.uniform(-0.3, 0.3)).rough(roughness::kWood));
  }
  return parts;
}

}  // namespace srf_simulator
