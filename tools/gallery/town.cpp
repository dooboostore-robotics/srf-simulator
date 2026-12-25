#include "gallery/entry.hpp"

namespace gallery {

void add_town(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"gable_house", 5.0, 2.0, 0.8},
      {"tower_block", 8.0, 3.0, 2.5},
      {"shop_block", 4.5, 1.5, 0.5},
      {"water_tank", 3.5, 1.6, 0.8},
      {"street_lamp", 2.4, 1.2, 1.0},
      {"hedge", 3.0, 1.0, 0.2},
      {"hot_air_balloon", 6.0, 3.0, 3.5},
      {"town_ground", 14.0, 10.0, 0.0},
      {"grass_hill", 1.1, 0.5, 0.1},
      {"ramp", 1.8, 0.8, 0.1},
      {"striped_pillar", 1.4, 0.7, 0.3},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
