#include "gallery/entry.hpp"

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

namespace gallery {

void add_town(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"gable_house", OBJ(GableHouse, 2.0, 1.6, 1.2, 0.6, seed), 5.0, 2.0, 0.8},
      {"tower_block", OBJ(TowerBlock, 1.8, 1.8, 5.0, seed), 8.0, 3.0, 2.5},
      {"shop_block", OBJ(ShopBlock, 1.4, 1.8, 0.9, seed), 4.5, 1.5, 0.5},
      {"water_tank", OBJ(WaterTank, 0.5, 1.2, seed), 3.5, 1.6, 0.8},
      {"street_lamp", OBJ(StreetLamp, 1.6, seed), 2.4, 1.2, 1.0},
      {"hedge", OBJ(Hedge, 3.0, 0.4, 0.1, seed), 3.0, 1.0, 0.2},
      {"hot_air_balloon", OBJ(HotAirBalloon, 0.7, 3.55, seed), 6.0, 3.0, 3.5},
      {"town_ground", OBJ(TownGround, 12.0, 12.0, seed), 14.0, 10.0, 0.0},
      {"grass_hill", OBJ(GrassHill, 0.3, 0.12, seed), 1.1, 0.5, 0.1},
      {"ramp", OBJ(Ramp, 0.6, 0.4, 0.1, seed), 1.8, 0.8, 0.1},
      {"striped_pillar", OBJ(StripedPillar, 0.08, 0.5, seed), 1.4, 0.7, 0.3},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
