// 벽 · 칸막이 · 기둥 오브젝트 (창 벽 · 유리 칸막이 · 벽화 · 흰 기둥 · 기둥 · 칸막이 · 포스터 · 살 · 벽돌 · 단상 · 돌망태) 가 seed 마다
// 구조가 실제로 다른지 (8 seed 중 5 가지 이상) 와 발자국이 생성자 인자를 넘지 않는지 (x · y 바운딩 상자가 인자 ±5 % 이내).
//   구조 지문: 그림 · 색 · 자리는 빼고, 보이는 조각의 종류 · 크기 (cm) · 메시 꼭짓점 수 만 센다 (test_variation_furniture.cpp 와 같은 방식).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <vector>

#include "srf_simulator/objects/brick_wall/brick_wall.hpp"
#include "srf_simulator/objects/gabion/gabion.hpp"
#include "srf_simulator/objects/glass_partition/glass_partition.hpp"
#include "srf_simulator/objects/mural_wall/mural_wall.hpp"
#include "srf_simulator/objects/partition/partition.hpp"
#include "srf_simulator/objects/pillar/pillar.hpp"
#include "srf_simulator/objects/poster_partition/poster_partition.hpp"
#include "srf_simulator/objects/slat_partition/slat_partition.hpp"
#include "srf_simulator/objects/step_platform/step_platform.hpp"
#include "srf_simulator/objects/white_column/white_column.hpp"
#include "srf_simulator/objects/window_wall/window_wall.hpp"
#include "test_framework.hpp"

namespace {

using Made = std::unique_ptr<srf_simulator::WorldObject>;
using Vec = std::array<double, 3>;

// 구조 지문: 보이는 조각 (얼룩 · 그림자 제외) 의 종류 · 크기를 cm 단위로 뭉갠 값 + 메시 꼭짓점 수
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

// 발자국: 보이는 조각 (얼룩 · 그림자 · 두께 1 cm 이하의 얇은 자국 제외) 의 꼭짓점 x · y 범위 (m)
Footprint footprint(const srf_simulator::WorldObject& object) {
  std::vector<srf_simulator::RobotVisual> visuals;
  object.visuals(visuals);
  Footprint f;
  for (const auto& v : visuals) {
    if (v.decal) continue;
    if (v.type == srf_simulator::RobotVisualType::Box && std::min({v.size[0], v.size[1], v.size[2]}) < 0.01) continue;  // 사용감 얼룩 · 긁힘 (얇은 판)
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

// 발자국이 반폭 (hx · hy) 의 5 % 안에 든다 (x 는 −hx ~ hx, y 는 −hy ~ hy)
bool within(const Footprint& f, double hx, double hy) {
  constexpr double kSlack = 1.05;
  return f.x0 >= -hx * kSlack && f.x1 <= hx * kSlack && f.y0 >= -hy * kSlack && f.y1 <= hy * kSlack;
}

constexpr int kMin = 5;

}  // namespace

SRF_TEST(wall_structure_differs_by_seed) {
  using namespace srf_simulator;
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<WindowWall>(4.0, 2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<GlassPartition>(4.0, 2.6, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<MuralWall>(4.0, 2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<WhiteColumn>(2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Pillar>(0.25, 2.6, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Partition>(1.6, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<PosterPartition>(2.4, 1.6, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<SlatPartition>(2.0, 1.6, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<BrickWall>(2.4, 0.2, 1.2, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<StepPlatform>(4.0, 2.4, 0.45, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Gabion>(1.8, 0.5, 0.9, s); }) >= kMin);
}

SRF_TEST(wall_footprint_stays_within_parameters) {
  using namespace srf_simulator;
  for (unsigned s = 0; s < 8; ++s) {
    // 창 벽: 길이 ±, 깊이는 바깥 창턱 0.16 m (생성자 인자 없음)
    CHECK(within(footprint(WindowWall(4.0, 2.9, s)), 2.0, 0.16));
    // 유리 칸막이: 길이 ±, 깊이는 손잡이 (0.042 m) 안
    CHECK(within(footprint(GlassPartition(4.0, 2.6, s)), 2.0, 0.05));
    // 벽화 벽: 길이 ±, 깊이 0.05 (벽 두께 절반; 꾸밈 판은 면 바로 위 0.0015 m)
    CHECK(within(footprint(MuralWall(4.0, 2.9, s)), 2.0, 0.05));
    // 흰 기둥: 반지름 0.125 (걸레받이 · 주두 · 네모 받침 포함)
    CHECK(within(footprint(WhiteColumn(2.9, s)), 0.13, 0.13));
    // 기둥: 반지름 인자 (받침 · 주두 1.04 배 까지)
    CHECK(within(footprint(Pillar(0.25, 2.6, s)), 0.25, 0.25));
    // 칸막이: 길이 ±, 깊이는 발 (0.18 m)
    CHECK(within(footprint(Partition(1.6, s)), 0.8, 0.18));
    // 포스터 칸막이: 길이 ±, 깊이는 벽 (0.05) + 포스터 틀 · 걸레받이 얇은 판 (0.002)
    CHECK(within(footprint(PosterPartition(2.4, 1.6, s)), 1.2, 0.055));
    // 살 칸막이: 길이 ±, 깊이 살 두께 (0.02) + 가로대 여유
    CHECK(within(footprint(SlatPartition(2.0, 1.6, s)), 1.0, 0.03));
    // 벽돌 벽: 길이 ±, 깊이 두께 (0.2 → 0.1 반폭). 끝 기둥 · 캡 돌은 벽 두께 안
    CHECK(within(footprint(BrickWall(2.4, 0.2, 1.2, s)), 1.2, 0.1));
    // 단상: 폭 ±, 깊이 ±. 계단 단은 깊이 안에 든다
    const Footprint step = footprint(StepPlatform(4.0, 2.4, 0.45, s));
    CHECK(within(step, 2.0, 1.2));
    // 돌망태: 길이 ±, 깊이 (0.5) 의 반
    CHECK(within(footprint(Gabion(1.8, 0.5, 0.9, s)), 0.9, 0.25));
  }
}
