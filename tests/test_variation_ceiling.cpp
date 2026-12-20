// 천장 · 바닥 오브젝트 (group B) 가 seed 마다 구조가 실제로 다른지 (8 seed 중 5 가지 이상) 와
// 발자국이 생성자 인자를 넘지 않는지 (x · y 바운딩 상자가 인자 ±5 % 이내).
//   구조 지문: 그림 · 색 · 자리는 빼고, 보이는 조각의 종류 · 크기 (cm) · 메시 꼭짓점 수 만 센다 (test_variation_furniture 와 같은 방식).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <vector>

#include "srf_simulator/objects/acoustic_ceiling/acoustic_ceiling.hpp"
#include "srf_simulator/objects/carpet_floor/carpet_floor.hpp"
#include "srf_simulator/objects/ceiling_diffuser/ceiling_diffuser.hpp"
#include "srf_simulator/objects/ceiling_grid/ceiling_grid.hpp"
#include "srf_simulator/objects/ceiling_light/ceiling_light.hpp"
#include "srf_simulator/objects/ceiling_speaker/ceiling_speaker.hpp"
#include "srf_simulator/objects/exit_sign/exit_sign.hpp"
#include "srf_simulator/objects/floor_tape/floor_tape.hpp"
#include "srf_simulator/objects/parquet_floor/parquet_floor.hpp"
#include "srf_simulator/objects/pendant_light/pendant_light.hpp"
#include "srf_simulator/objects/smoke_detector/smoke_detector.hpp"
#include "srf_simulator/objects/sprinkler/sprinkler.hpp"
#include "srf_simulator/objects/wavy_floor/wavy_floor.hpp"
#include "test_framework.hpp"

namespace {

using Made = std::unique_ptr<srf_simulator::WorldObject>;
using Vec = std::array<double, 3>;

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
  void add_local(const srf_engine::msgs::Transform& t, const Vec& local) {
    const Vec r = rotate(t.rotation, local);
    const double x = r[0] + t.translation.x, y = r[1] + t.translation.y;
    x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
  }
};

// 발자국 (그림 · 얼룩 제외): 조각마다 꼭짓점 · 모서리를 모두 넣는다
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
        for (const double sx : {-1.0, 1.0})
          for (const double sy : {-1.0, 1.0}) f.add_local(v.transform, {sx * v.radius, sy * v.radius, 0.0});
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

// 발자국이 중심 기준 반폭 (hx · hy) 의 5 % 안에 든다
bool within(const Footprint& f, double hx, double hy) {
  constexpr double kSlack = 1.05;
  return f.x0 >= -hx * kSlack && f.x1 <= hx * kSlack && f.y0 >= -hy * kSlack && f.y1 <= hy * kSlack;
}

constexpr int kMin = 5;

}  // namespace

SRF_TEST(ceiling_structure_differs_by_seed) {
  using namespace srf_simulator;
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<AcousticCeiling>(4.0, 3.0, 2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<CeilingGrid>(4.0, 3.0, 2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<CeilingLight>(2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<CeilingDiffuser>(2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<CeilingSpeaker>(2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<SmokeDetector>(2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<Sprinkler>(2.9, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<ExitSign>(2.7, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<PendantLight>(1.6, 2.9, 0.8, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<ParquetFloor>(4.0, 3.0, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<CarpetFloor>(3.0, 3.0, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<FloorTape>(2.4, 2.0, s); }) >= kMin);
  CHECK(structures([](unsigned s) -> Made { return std::make_unique<WavyFloor>(3.0, 3.0, std::string("parquet"), 1.2, 0.0, 0.0, s); }) >= kMin);
}

SRF_TEST(ceiling_footprint_stays_within_parameters) {
  using namespace srf_simulator;
  for (unsigned s = 0; s < 8; ++s) {
    CHECK(within(footprint(AcousticCeiling(4.0, 3.0, 2.9, s)), 2.0, 1.5));
    CHECK(within(footprint(CeilingGrid(4.0, 3.0, 2.9, s)), 2.0, 1.5));
    CHECK(within(footprint(CeilingLight(2.9, s)), 0.33, 0.33));
    CHECK(within(footprint(CeilingDiffuser(2.9, s)), 0.30, 0.30));
    CHECK(within(footprint(CeilingSpeaker(2.9, s)), 0.12, 0.12));
    CHECK(within(footprint(SmokeDetector(2.9, s)), 0.07, 0.07));
    CHECK(within(footprint(Sprinkler(2.9, s)), 0.05, 0.05));
    CHECK(within(footprint(ParquetFloor(4.0, 3.0, s)), 2.0, 1.5));
    CHECK(within(footprint(CarpetFloor(3.0, 3.0, s)), 1.5, 1.5));
  }
}
