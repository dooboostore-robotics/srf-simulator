#include "gallery/entry.hpp"

namespace gallery {

void add_devices(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"laptop", 0.75, 0.45, 0.1},
      {"forklift", 4.4, 2.2, 0.95, 0.4},
      {"conveyor", 4.8, 2.4, 0.6},
      {"worker", 3.4, 1.7, 0.95},
      {"jumbo_bag", 3.0, 1.9, 0.5},
      {"pallet", 2.4, 1.5, 0.05},
      {"pallet_boxes", 2.8, 1.7, 0.4},
      {"bale", 3.0, 1.8, 0.5},
      {"steel_column", 5.0, 1.6, 1.2},
      {"bollard", 2.0, 1.0, 0.45},
      {"roller_shutter", 6.5, 2.2, 1.9},
      {"sign", 1.8, 0.4, 0.15},
      {"hopper", 4.4, 2.6, 1.1},
      {"baler", 7.0, 3.0, 1.4},
      {"wheelie_bin", 3.0, 1.9, 0.55},
      {"mesh_cage", 3.4, 2.1, 0.75},
      {"workbench", 2.6, 1.8, 0.5},
      {"fire_extinguisher", 1.1, 0.6, 0.22},
      {"sorting_basket", 1.0, 0.7, 0.05},
      {"monitor", 1.0, 0.6, 0.2},
      {"desk_lamp", 1.0, 0.6, 0.25},
      {"planter", 1.6, 1.0, 0.3},
      {"potted_plant", 2.0, 1.2, 0.6},
      {"crate", 1.8, 1.0, 0.2},
      {"barrel", 3.0, 1.6, 0.5},
      {"stool", 1.4, 0.9, 0.3},
      {"rug", 3.0, 2.6, 0.0},
      {"litter", 2.2, 1.8, 0.0},
      {"floor_outlet", 1.2, 0.9, 0.1},
      {"floor_damage", 2.2, 1.9, 0.0},
      {"olive_tree", 4.0, 1.6, 1.0},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
