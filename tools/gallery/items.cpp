#include "gallery/entry.hpp"

#include "srf_simulator/objects/acrylic_wall/acrylic_wall.hpp"
#include "srf_simulator/objects/apriltag/apriltag.hpp"
#include "srf_simulator/objects/cardboard_box/cardboard_box.hpp"
#include "srf_simulator/objects/coca_cola_can/coca_cola_can.hpp"
#include "srf_simulator/objects/emong_carton/emong_carton.hpp"
#include "srf_simulator/objects/maze_pillar/maze_pillar.hpp"
#include "srf_simulator/objects/pokemon_soda_bottle/pokemon_soda_bottle.hpp"
#include "srf_simulator/objects/recycling_bin/recycling_bin.hpp"

namespace gallery {

using srf_simulator::EmongCarton;
using srf_simulator::MazePillar;

void add_items(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"coca_cola_can", OBJ(CocaColaCan, false, seed), 0.3, 0.13, 0.065},
      {"coca_cola_can_crushed", OBJ(CocaColaCan, true, seed), 0.3, 0.12, 0.055},
      {"pokemon_soda_bottle", OBJ(PokemonSodaBottle, false, false, 0.0, seed), 0.42, 0.17, 0.085},
      {"pokemon_soda_bottle_crushed", OBJ(PokemonSodaBottle, false, true, 0.0, seed), 0.42, 0.17, 0.085},
      {"emong_carton_choco", OBJ(EmongCarton, EmongCarton::Flavor::Choco, false, seed), 0.3, 0.13, 0.05},
      {"emong_carton_matcha_crushed", OBJ(EmongCarton, EmongCarton::Flavor::Matcha, true, seed), 0.3, 0.12, 0.05},
      {"cardboard_box", OBJ(CardboardBox, seed), 0.6, 0.3, 0.1},
      {"cardboard_box_crushed", OBJ(CardboardBox, seed, true), 0.6, 0.3, 0.1},
      {"recycling_bin", OBJ(RecyclingBin, 30, seed), 0.6, 0.35, 0.07},
      {"acrylic_wall", OBJ(AcrylicWall, 0.6, 0.3, 0.012, seed), 0.9, 0.45, 0.15},
      {"maze_pillar_connector", OBJ(MazePillar, MazePillar::Kind::Connector, 0.04, 0.305, seed), 0.45, 0.2, 0.15},
      {"maze_pillar_profile", OBJ(MazePillar, MazePillar::Kind::Profile, 0.04, 0.305, seed), 0.45, 0.2, 0.15},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
