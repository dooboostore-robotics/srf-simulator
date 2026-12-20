// 물건 (캔 · 페트병 · 종이팩 · 골판지 상자 · 수거함 · 아크릴 벽 · 미로 기둥) 이 seed 마다 모양이 실제로 다른지 — 8 seed 중 6 가지 이상
#include <memory>

#include "srf_simulator/objects/acrylic_wall/acrylic_wall.hpp"
#include "srf_simulator/objects/cardboard_box/cardboard_box.hpp"
#include "srf_simulator/objects/coca_cola_can/coca_cola_can.hpp"
#include "srf_simulator/objects/emong_carton/emong_carton.hpp"
#include "srf_simulator/objects/maze_pillar/maze_pillar.hpp"
#include "srf_simulator/objects/pokemon_soda_bottle/pokemon_soda_bottle.hpp"
#include "srf_simulator/objects/recycling_bin/recycling_bin.hpp"
#include "test_framework.hpp"
#include "variation.hpp"

namespace {

using Made = std::unique_ptr<srf_simulator::WorldObject>;

}  // namespace

SRF_TEST(items_look_different_by_seed) {
  using namespace srf_simulator;
  constexpr int kMin = 6, kSeeds = 8;
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<CocaColaCan>(false, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<CocaColaCan>(true, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<PokemonSodaBottle>(false, false, 0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<PokemonSodaBottle>(false, true, 0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<EmongCarton>(EmongCarton::Flavor::Choco, false, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<EmongCarton>(EmongCarton::Flavor::Matcha, true, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<CardboardBox>(s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<CardboardBox>(s, true); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<RecyclingBin>(30, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<AcrylicWall>(0.6, 0.3, 0.012, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<MazePillar>(MazePillar::Kind::Connector, 0.04, 0.305, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<MazePillar>(MazePillar::Kind::Profile, 0.04, 0.305, s); }, kSeeds) >= kMin);
}
