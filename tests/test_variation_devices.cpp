// 사무기기 · 소품 (노트북 · 모니터 · 스탠드 · 화분 · 올리브 · 상자 · 드럼통 · 의자 · 러그 · 잡동사니 · 바닥 콘센트 · 바닥 손상) 이 seed 마다 모양이 실제로 다른지 — 8 seed 중 6 가지 이상
#include <memory>

#include "srf_simulator/objects/barrel/barrel.hpp"
#include "srf_simulator/objects/crate/crate.hpp"
#include "srf_simulator/objects/desk_lamp/desk_lamp.hpp"
#include "srf_simulator/objects/floor_damage/floor_damage.hpp"
#include "srf_simulator/objects/floor_outlet/floor_outlet.hpp"
#include "srf_simulator/objects/laptop/laptop.hpp"
#include "srf_simulator/objects/litter/litter.hpp"
#include "srf_simulator/objects/monitor/monitor.hpp"
#include "srf_simulator/objects/olive_tree/olive_tree.hpp"
#include "srf_simulator/objects/planter/planter.hpp"
#include "srf_simulator/objects/potted_plant/potted_plant.hpp"
#include "srf_simulator/objects/rug/rug.hpp"
#include "srf_simulator/objects/stool/stool.hpp"
#include "test_framework.hpp"
#include "variation.hpp"

namespace {

using Made = std::unique_ptr<srf_simulator::WorldObject>;

}  // namespace

SRF_TEST(devices_look_different_by_seed) {
  using namespace srf_simulator;
  constexpr int kMin = 6, kSeeds = 8;
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Laptop>(0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Monitor>(0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<DeskLamp>(0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Planter>(0.2, 0.5, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<PottedPlant>(1.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<OliveTree>(s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Crate>(0.45, 0.4, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Barrel>(0.3, 1.1, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Stool>(0.2, 0.45, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Rug>(1.6, 1.0, 0.0, 0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Litter>(0.8, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<FloorOutlet>(0.8, 0.0, 0.75, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<FloorDamage>(0.8, s); }, kSeeds) >= kMin);
}
