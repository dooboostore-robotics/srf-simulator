// 마을 · 바깥 오브젝트 (집 · 빌딩 · 상가 · 물탱크 · 가로등 · 울타리 · 열기구 · 바닥 · 언덕 · 경사로 · 기둥) 가
// seed 마다 구조 (조각 종류 · 크기 · 메시 크기) 가 실제로 다른지 (8 seed 중 5 가지 이상) 와
// 발자국이 생성자 인자를 넘지 않는지 (x · y 범위가 인자 + 3 % 이내). 구조 지문 · 발자국 도우미는 test_variation_furniture.cpp 와 같은 방식.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <vector>

#include "srf_simulator/objects/gable_house/gable_house.hpp"
#include "srf_simulator/objects/grass_hill/grass_hill.hpp"
#include "srf_simulator/objects/hedge/hedge.hpp"
#include "srf_simulator/objects/hot_air_balloon/hot_air_balloon.hpp"
#include "srf_simulator/objects/ramp/ramp.hpp"
#include "srf_simulator/objects/shop_block/shop_block.hpp"
#include "srf_simulator/objects/street_lamp/street_lamp.hpp"
#include "srf_simulator/objects/striped_pillar/striped_pillar.hpp"
#include "srf_simulator/objects/town_ground/town_ground.hpp"
#include "srf_simulator/objects/tower_block/tower_block.hpp"
#include "srf_simulator/objects/water_tank/water_tank.hpp"
#include "test_framework.hpp"

namespace {

using Made = std::unique_ptr<srf_simulator::WorldObject>;
using Vec = std::array<double, 3>;

// 구조 지문: 보이는 조각 (그림자 · 얼룩 제외) 의 종류 · 크기 (cm) + 메시 꼭짓점 수. 색 · 그림 · 자리는 뺀다
std::uint64_t structure_hash(const srf_simulator::WorldObject& object) {
  std::vector<srf_simulator::RobotVisual> visuals;
  object.visuals(visuals);
  std::uint64_t h = 1469598103934665603ULL;
  const auto mix = [&h](std::int64_t v) {
    h ^= static_cast<std::uint64_t>(v);
    h *= 1099511628211ULL;
  };
  for (const auto& v : visuals) {
    if (v.decal) continue;
    mix(static_cast<std::int64_t>(v.type));
    for (double s : v.size) mix(std::llround(s * 100.0));
    mix(std::llround(v.radius * 100.0));
    mix(std::llround(v.length * 100.0));
    mix(v.mesh ? static_cast<std::int64_t>(v.mesh->positions.size()) : -1);
    if (v.mesh) {  // 메시 모양: 꼭짓점 자리 (1 cm) 까지 — 같은 크기라도 옆모양 (돔 · 물방울) 이 다르면 다른 구조
      for (const auto& p : v.mesh->positions)
        for (int k = 0; k < 3; ++k) mix(std::llround(static_cast<double>(p[k]) * 100.0));
    }
  }
  return h;
}

int structures(const std::function<Made(unsigned)>& make, int seeds = 8) {
  std::set<std::uint64_t> seen;
  for (int s = 0; s < seeds; ++s) seen.insert(structure_hash(*make(static_cast<unsigned>(s))));
  return static_cast<int>(seen.size());
}

// 발자국: 보이는 조각 (그림자 · 얼룩 제외) 을 모두 감싸는 x · y 범위 (m). 회전은 조각의 쿼터니언 그대로
Vec rotate(const srf_engine::msgs::Quaternion& q, const Vec& p) {
  const double cx = q.y * p[2] - q.z * p[1], cy = q.z * p[0] - q.x * p[2], cz = q.x * p[1] - q.y * p[0];
  const double dx = q.y * cz - q.z * cy, dy = q.z * cx - q.x * cz, dz = q.x * cy - q.y * cx;
  return {p[0] + 2.0 * q.w * cx + 2.0 * dx, p[1] + 2.0 * q.w * cy + 2.0 * dy, p[2] + 2.0 * q.w * cz + 2.0 * dz};
}

struct Footprint {
  double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
  void add(const Vec& p) {
    x0 = std::min(x0, p[0]), x1 = std::max(x1, p[0]);
    y0 = std::min(y0, p[1]), y1 = std::max(y1, p[1]);
  }
  void add_local(const srf_engine::msgs::Transform& t, const Vec& local) {
    const Vec r = rotate(t.rotation, local);
    add({r[0] + t.translation.x, r[1] + t.translation.y, r[2] + t.translation.z});
  }
};

Footprint footprint(const srf_simulator::WorldObject& object) {
  std::vector<srf_simulator::RobotVisual> visuals;
  object.visuals(visuals);
  Footprint f;
  for (const auto& v : visuals) {
    if (v.decal) continue;
    switch (v.type) {
      case srf_simulator::RobotVisualType::Box:
        for (const double sx : {-0.5, 0.5})
          for (const double sy : {-0.5, 0.5})
            for (const double sz : {-0.5, 0.5}) f.add_local(v.transform, {sx * v.size[0], sy * v.size[1], sz * v.size[2]});
        break;
      case srf_simulator::RobotVisualType::Cylinder:
      case srf_simulator::RobotVisualType::Capsule:
        for (const double sz : {-0.5, 0.5})
          for (const double sx : {-1.0, 1.0})
            for (const double sy : {-1.0, 1.0}) f.add_local(v.transform, {sx * v.radius, sy * v.radius, sz * v.length});
        break;
      case srf_simulator::RobotVisualType::Sphere:
        for (const double sx : {-1.0, 1.0})
          for (const double sy : {-1.0, 1.0}) f.add_local(v.transform, {sx * v.radius, sy * v.radius, 0.0});
        break;
      case srf_simulator::RobotVisualType::Mesh:
        if (v.mesh)
          for (const auto& p : v.mesh->positions) f.add_local(v.transform, {p[0], p[1], p[2]});
        break;
    }
  }
  return f;
}

// 발자국이 반폭 (hx · hy) 의 3 % 안에 든다
bool within(const Footprint& f, double hx, double hy) {
  constexpr double kSlack = 1.03;
  return f.x0 >= -hx * kSlack && f.x1 <= hx * kSlack && f.y0 >= -hy * kSlack && f.y1 <= hy * kSlack;
}

constexpr int kMin = 5;

}  // namespace

SRF_TEST(town_structure_differs_by_seed) {
  using namespace srf_simulator;
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<GableHouse>(2.0, 1.6, 1.2, 0.6, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<TowerBlock>(1.8, 1.8, 5.0, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<ShopBlock>(1.4, 1.8, 0.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<WaterTank>(0.5, 1.2, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<StreetLamp>(1.6, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Hedge>(3.0, 0.4, 0.1, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<HotAirBalloon>(0.7, 3.55, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<TownGround>(12.0, 12.0, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<GrassHill>(0.3, 0.12, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Ramp>(0.6, 0.4, 0.1, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<StripedPillar>(0.08, 0.5, s); }) >= kMin);
}

SRF_TEST(town_footprint_stays_within_parameters) {
  using namespace srf_simulator;
  for (unsigned s = 0; s < 8; ++s) {
    // 집: 처마 (0.1) 와 현관 차양 · 기둥 (앞으로 0.14) 까지 여유
    CHECK(within(footprint(GableHouse(2.0, 1.6, 1.2, 0.6, s)), 1.0 + 0.15, 0.8 + 0.15));
    CHECK(within(footprint(TowerBlock(1.8, 1.8, 5.0, s)), 0.9, 0.9));
    // 상가: 차양 (앞으로 0.14)
    CHECK(within(footprint(ShopBlock(1.4, 1.8, 0.9, s)), 0.7, 0.9 + 0.24));
    // 물탱크: 눕힌 통은 길이 1.6 × 높이 의 절반 (0.8 × 1.2 = 0.96) 까지
    CHECK(within(footprint(WaterTank(0.5, 1.2, s)), 0.96, 0.5));
    CHECK(within(footprint(StreetLamp(1.6, s)), 0.33, 0.33));
    CHECK(within(footprint(Hedge(3.0, 0.4, 0.1, s)), 1.5, 0.05 + 0.02));
    CHECK(within(footprint(HotAirBalloon(0.7, 3.55, s)), 0.7, 0.7));
    CHECK(within(footprint(TownGround(12.0, 12.0, s)), 6.0, 6.0));
    CHECK(within(footprint(GrassHill(0.3, 0.12, s)), 0.3, 0.3));
    CHECK(within(footprint(Ramp(0.6, 0.4, 0.1, s)), 0.3, 0.2 + 0.03));
    CHECK(within(footprint(StripedPillar(0.08, 0.5, s)), 0.092, 0.092));
  }
}
