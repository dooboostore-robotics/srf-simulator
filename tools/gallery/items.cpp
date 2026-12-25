#include "gallery/entry.hpp"

namespace gallery {

void add_items(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"coca_cola_can", 0.3, 0.13, 0.065},
      {"coca_cola_can_crushed", 0.3, 0.12, 0.055},
      {"pokemon_soda_bottle", 0.42, 0.17, 0.085},
      {"pokemon_soda_bottle_crushed", 0.42, 0.17, 0.085},
      {"emong_carton_choco", 0.3, 0.13, 0.05},
      {"emong_carton_matcha_crushed", 0.3, 0.12, 0.05},
      {"cardboard_box", 0.6, 0.3, 0.1},
      {"cardboard_box_crushed", 0.6, 0.3, 0.1},
      {"recycling_bin", 0.6, 0.35, 0.07},
      {"acrylic_wall", 0.9, 0.45, 0.15},
      {"maze_pillar_connector", 0.45, 0.2, 0.15},
      {"maze_pillar_profile", 0.45, 0.2, 0.15},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
