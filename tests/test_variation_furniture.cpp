// 가구 (책상 · 탁자 · 의자 · 서랍장 · 책장 …) 가 seed 마다 모양 · 구조가 실제로 다른지 — 8 seed 중 6 가지 이상.
//   variation::distinct_looks 는 색 · 자리 (jitter) 도 세어 늘 통과하므로, 여기서는 구조만 센다:
//   그림 · 색 · 자리는 빼고, 보이는 조각의 종류 · 크기 (cm) · 메시 꼭짓점 수 만 지문으로 삼는다.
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
#include "test_framework.hpp"

namespace {

using Made = std::unique_ptr<srf_simulator::WorldObject>;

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
