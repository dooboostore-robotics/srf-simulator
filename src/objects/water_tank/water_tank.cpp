#include "srf_simulator/objects/water_tank/water_tank.hpp"

#include <cmath>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = kPi / 2.0;

// 눕힌 회전체 (축 x): 세운 회전체 (축 z) 를 (x, y, z) → (z, y, −x) 로 돌린다
std::shared_ptr<const Mesh> lay_down(std::shared_ptr<const Mesh> upright) {
  auto mesh = std::make_shared<Mesh>(*upright);
  for (auto& p : mesh->positions) p = {p[2], p[1], -p[0]};
  for (auto& n : mesh->normals) n = {n[2], n[1], -n[0]};
  return mesh;
}

// 받침 다리 (철 기둥, 그림만 · 부딪히지 않는다)
SolidPart leg(double x, double y, double h) { return cyl(x, y, 0.03, 0.0, h, {0.45, 0.45, 0.47}, false).with({"metal_2", 0.3, 0.5}); }
}  // namespace

WaterTank::WaterTank(double radius, double height, unsigned seed) : Solid(worn(make_parts(radius, height, seed), seed, Wear::plastic()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> WaterTank::make_parts(double radius, double height, unsigned seed) {
  Variation v(seed);
  const int kind = v.pick(4);
  std::vector<SolidPart> parts;
  if (kind == 0) {  // 둥근 통 (받침 다리 넷)
    const double lift = 0.12 * height;
    // 통 옆모양 (반지름 · 높이): 아래 모서리 · 몸통 · 둥근 뚜껑. 회전체
    const std::vector<Vec2f> profile{{0.85 * radius, lift}, {radius, lift + 0.02 * height}, {radius, 0.88 * height}, {0.92 * radius, 0.95 * height},
                                     {0.5 * radius, height}, {0.0, height}};
    parts.push_back(mesh_part(lathe(profile, 40), 0, 0, 0, v.shade({0.2, 0.6, 0.6}, 0.06)).with({"plastic_1", 0.6, 0.3}));
    parts.push_back(hidden(cyl(0, 0, radius * 0.9, 0.0, height, {0.2, 0.6, 0.6})));  // 통 전체의 충돌 (받침 다리는 그림뿐)
    for (int i = 0; i < 4; ++i) {
      const double angle = kPi / 4.0 + kHalfPi * i;
      parts.push_back(leg(0.7 * radius * std::cos(angle), 0.7 * radius * std::sin(angle), lift));
    }
  } else if (kind == 1) {  // 높은 통 (사각 받침 · 바깥 사다리 · 꼭대기 뚜껑)
    const double lift = 0.25 * height;
    const std::vector<Vec2f> profile{{0.0, lift}, {radius, lift}, {radius, height * 0.96}, {radius * 0.9, height}, {0.0, height}};
    parts.push_back(mesh_part(lathe(profile, 40), 0, 0, 0, v.shade({0.75, 0.77, 0.8}, 0.05)).with({"brushed_metal", 0.5, 0.6}).metal());
    parts.push_back(hidden(cyl(0, 0, radius, 0.0, height, {0.75, 0.77, 0.8})));
    for (const double sx : {-1.0, 1.0}) {  // 사각 받침 기둥 넷 (모서리)
      for (const double sy : {-1.0, 1.0}) parts.push_back(leg(sx * 0.7 * radius, sy * 0.7 * radius, lift));
    }
    // 사다리 (몸통 +x 쪽 바깥): 난간 둘 · 디딤대
    const double ladder_x = radius + 0.02, top = height * 0.9;
    for (const double sy : {-1.0, 1.0}) parts.push_back(box(ladder_x, sy * 0.12, 0.012, 0.012, 0.0, top, {0.3, 0.3, 0.32}, false).with({"metal_2", 0.3, 0.5}));
    for (int i = 1; i <= 6; ++i) parts.push_back(box(ladder_x, 0.0, 0.012, 0.12, top * i / 7.0, 0.02, {0.3, 0.3, 0.32}, false).with({"metal_2", 0.3, 0.5}));
  } else if (kind == 2) {  // 공 탱크 (다리 셋)
    const double lift = 0.35 * height, zc = lift + radius;
    std::vector<Vec2f> profile;  // 구의 옆모양 (아래 극 → 위 극)
    for (int i = 0; i <= 16; ++i) {
      const double phi = -kHalfPi + kPi * i / 16.0;
      profile.push_back({radius * std::cos(phi), zc + radius * std::sin(phi)});
    }
    profile.front()[0] = 0.0, profile.back()[0] = 0.0;
    parts.push_back(mesh_part(lathe(profile, 40), 0, 0, 0, v.shade({0.25, 0.4, 0.75}, 0.05)).with({"plastic_1", 0.6, 0.4}));
    parts.push_back(hidden(sphere(0, 0, radius, zc, {0.25, 0.4, 0.75})));
    for (int i = 0; i < 3; ++i) {
      const double angle = -kHalfPi + 2.0 * kPi / 3.0 * i;
      parts.push_back(leg(0.6 * radius * std::cos(angle), 0.6 * radius * std::sin(angle), zc - radius));
    }
  } else {  // 눕힌 통 (받침 둘)
    const double length = 1.6 * height, lift = 0.3 * height, zc = lift + radius;
    const std::vector<Vec2f> profile{{0.0, -length / 2}, {radius, -length / 2}, {radius, length / 2}, {0.0, length / 2}};
    parts.push_back(mesh_part(lay_down(lathe(profile, 40)), 0, 0, zc, v.shade({0.95, 0.95, 0.92}, 0.03)).with({"plastic_1", 0.6, 0.3}));
    parts.push_back(hidden(lying(SolidShape::Cylinder, 0, 0, zc, radius, length, 0.0, {0.95, 0.95, 0.92})));
    for (const double sx : {-0.3, 0.3}) {  // 받침 (둘레를 감싼 판 + 기둥)
      parts.push_back(box(sx * length, 0.0, 0.05, 0.7 * radius, lift * 0.3, lift * 0.7, {0.4, 0.4, 0.42}, false).with({"metal_2", 0.3, 0.5}));
      for (const double sy : {-1.0, 1.0}) parts.push_back(leg(sx * length, sy * 0.6 * radius, lift * 0.3));
    }
  }
  return parts;
}

}  // namespace srf_simulator
