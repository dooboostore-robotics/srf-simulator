#include "gallery/entry.hpp"

#include "srf_simulator/objects/door/door.hpp"
#include "srf_simulator/objects/partition/partition.hpp"

namespace gallery {

void add_building(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"door", OBJ(Door, 0.95, 2.1, 0.12, seed), 3.6, 1.6, 1.0},
      {"partition", OBJ(Partition, 1.0, seed), 2.4, 1.4, 0.8},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
