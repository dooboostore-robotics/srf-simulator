// 가구 (책상 · 탁자 · 의자 · 서랍장 · 책장 …) 가 seed 마다 모양 · 구조가 실제로 다른지 (8 seed 중 6 가지 이상) 와
// 발자국이 생성자 인자를 넘지 않는지 (x · y 바운딩 상자가 인자 ±3 % 이내).
//   variation::distinct_looks 는 색 · 자리 (jitter) 도 세어 늘 통과하므로, 구조 지문은 따로 센다:
//   그림 · 색 · 자리는 빼고, 보이는 조각의 종류 · 크기 (cm) · 메시 꼭짓점 수 만 지문으로 삼는다.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <vector>

#include "srf_simulator/objects/arc_desk/arc_desk.hpp"
#include "srf_simulator/objects/bench/bench.hpp"
#include "srf_simulator/objects/bookshelf/bookshelf.hpp"
#include "srf_simulator/objects/cabinet/cabinet.hpp"
#include "srf_simulator/objects/chair/chair.hpp"
#include "srf_simulator/objects/desk/desk.hpp"
#include "srf_simulator/objects/office_chair/office_chair.hpp"
#include "srf_simulator/objects/pedestal/pedestal.hpp"
#include "srf_simulator/objects/reception_counter/reception_counter.hpp"
#include "srf_simulator/objects/table/table.hpp"
#include "srf_simulator/worlds/coworking_world.hpp"
#include "test_framework.hpp"

namespace {

using Made = std::unique_ptr<srf_simulator::WorldObject>;
using Vec = std::array<double, 3>;

// 구조 지문: 보이는 조각 (그림자 · 얼룩 제외) 의 종류 · 크기를 cm 단위로 뭉갠 값 + 메시 꼭짓점 수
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
  }
  return h;
}

int structures(const std::function<Made(unsigned)>& make, int seeds = 8) {
  std::set<std::uint64_t> seen;
  for (int s = 0; s < seeds; ++s) seen.insert(structure_hash(*make(static_cast<unsigned>(s))));
  return static_cast<int>(seen.size());
}

// 발자국: 보이는 조각 (그림자 · 얼룩 제외) 을 모두 감싸는 x · y 범위 (m). 회전은 조각의 쿼터니언 그대로 적용한다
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
      case srf_simulator::RobotVisualType::Capsule:  // 양 끝 (축 방향) 에 반지름만큼 더한다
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

constexpr int kMin = 6;

}  // namespace

SRF_TEST(furniture_structure_differs_by_seed) {
  using namespace srf_simulator;
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Desk>(2.0, 0.8, std::array<double, 3>{0.95, 0.95, 0.94}, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<ArcDesk>(5.0, 25.0, 155.0, 0.8, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Table>(2.8, 1.2, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Bench>(1.6, 0.24, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Chair>(0.18, 0.45, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<OfficeChair>(0.45, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Cabinet>(0.6, 1.0, 1.0, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Bookshelf>(0.4, 0.8, 1.8, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Pedestal>(s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<ReceptionCounter>(3.0, 0.6, s); }) >= kMin);
}

SRF_TEST(furniture_footprint_stays_within_parameters) {
  using namespace srf_simulator;
  for (unsigned s = 0; s < 8; ++s) {
    const std::array<double, 3> top{0.95, 0.95, 0.94};
    CHECK(within(footprint(Desk(2.0, 0.8, top, s)), 1.0, 0.4));
    // 곡선 책상: 호의 반지름 + 깊이의 절반 (반지름 방향 바깥 끝) 안에
    const Footprint arc = footprint(ArcDesk(5.0, 25.0, 155.0, 0.8, s));
    CHECK(within(arc, 5.0 + 0.4, 5.0 + 0.4));
    CHECK(within(footprint(Table(2.8, 1.2, s)), 1.4, 0.6));
    CHECK(within(footprint(Bench(1.6, 0.24, s)), 0.8, 0.12));
    // 의자: 반지름 인자 × 1.15 (앉는 판 반폭) 가 발자국
    CHECK(within(footprint(Chair(0.18, 0.45, s)), 0.18 * 1.15, 0.18 * 1.15));
    // 사무 의자: 바퀴 반지름 기준 (받침 0.3 + 바퀴 0.026) 에 여유
    CHECK(within(footprint(OfficeChair(0.45, s)), 0.34, 0.34));
    CHECK(within(footprint(Cabinet(0.6, 1.0, 1.0, s)), 0.3, 0.5));
    CHECK(within(footprint(Bookshelf(0.4, 0.8, 1.8, s)), 0.2, 0.4));
    CHECK(within(footprint(Pedestal(s)), 0.2, 0.25));
    CHECK(within(footprint(ReceptionCounter(3.0, 0.6, s)), 1.5, 0.3));
  }
}

// 책상은 제 다리 · 서랍 보조대로 서 있다 (한쪽이 떠 있으면 기운다)
SRF_TEST(desk_stands_level) {
  using namespace srf_simulator;
  World world;
  world.enable_physics();
  std::vector<WorldObject*> desks;
  for (unsigned s = 0; s < 9; ++s) desks.push_back(world.add(std::make_unique<Desk>(2.0, 0.8, std::array<double, 3>{0.95, 0.95, 0.94}, s), srf_engine::msgs::Pose2D{3.0 * s, 0.0, 0.0}));
  for (unsigned s = 0; s < 9; ++s) desks.push_back(world.add(std::make_unique<ArcDesk>(5.0, 25.0, 155.0, 0.8, s), srf_engine::msgs::Pose2D{14.0 * s, 10.0, 0.0}));
  for (int i = 0; i < 500; ++i) world.step(0.002);
  for (const auto* desk : desks) {
    CHECK(std::abs(desk->z) < 0.005);
    CHECK(std::abs(desk->orientation[0]) > 0.99999);  // 0.5° 안
  }
}

// 가구를 놓은 월드에서 물건이 겹쳐 튀지 않는다 (월드 seed 여럿)
SRF_TEST(coworking_furniture_does_not_jump) {
  using namespace srf_simulator;
  for (const unsigned seed : {1U, 2U, 3U, 7U}) {
    worlds::CoworkingWorld world(seed);
    world.step(0.002);
    std::vector<srf_engine::msgs::Pose2D> start;
    for (const auto& object : world.objects()) start.push_back(object->pose);
    for (int i = 0; i < 500; ++i) world.step(0.002);
    for (std::size_t i = 0; i < start.size(); ++i) {
      const auto& object = *world.objects()[i];
      const double moved = std::hypot(object.pose.x - start[i].x, object.pose.y - start[i].y);
      if (moved > 0.02) std::printf("  seed %u: %s #%zu %.3f m\n", seed, object.kind().c_str(), i, moved);
      CHECK(moved < 0.02);
    }
  }
}
