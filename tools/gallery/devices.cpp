#include "gallery/entry.hpp"

#include "srf_simulator/objects/barrel/barrel.hpp"
#include "srf_simulator/objects/crate/crate.hpp"
#include "srf_simulator/objects/desk_lamp/desk_lamp.hpp"
#include "srf_simulator/objects/laptop/laptop.hpp"
#include "srf_simulator/objects/monitor/monitor.hpp"
#include "srf_simulator/objects/floor_damage/floor_damage.hpp"
#include "srf_simulator/objects/floor_outlet/floor_outlet.hpp"
#include "srf_simulator/objects/litter/litter.hpp"
#include "srf_simulator/objects/olive_tree/olive_tree.hpp"
#include "srf_simulator/objects/planter/planter.hpp"
#include "srf_simulator/objects/potted_plant/potted_plant.hpp"
#include "srf_simulator/objects/rug/rug.hpp"
#include "srf_simulator/objects/stool/stool.hpp"

namespace gallery {

void add_devices(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"laptop", OBJ(Laptop, 0.0, seed), 0.75, 0.45, 0.1},
      {"monitor", OBJ(Monitor, 0.0, seed), 1.0, 0.6, 0.2},
      {"desk_lamp", OBJ(DeskLamp, 0.0, seed), 1.0, 0.6, 0.25},
      {"planter", OBJ(Planter, 0.2, 0.5, seed), 1.6, 1.0, 0.3},
      {"potted_plant", OBJ(PottedPlant, 1.0, seed), 2.0, 1.2, 0.6},
      {"crate", OBJ(Crate, 0.45, 0.4, seed), 1.8, 1.0, 0.2},
      {"barrel", OBJ(Barrel, 0.3, 1.1, seed), 3.0, 1.6, 0.5},
      {"stool", OBJ(Stool, 0.2, 0.45, seed), 1.4, 0.9, 0.3},
      {"rug", OBJ(Rug, 1.6, 1.0, 0.0, 0.0, seed), 3.0, 2.6, 0.0},
      {"litter", OBJ(Litter, 0.8, seed), 2.2, 1.8, 0.0},
      {"floor_outlet", OBJ(FloorOutlet, 0.8, 0.0, 0.75, seed), 1.2, 0.9, 0.1},
      {"floor_damage", OBJ(FloorDamage, 0.8, seed), 2.2, 1.9, 0.0},
      {"olive_tree", OBJ(OliveTree, seed), 4.0, 1.6, 1.0},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
