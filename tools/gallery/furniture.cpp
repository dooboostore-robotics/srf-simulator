#include "gallery/entry.hpp"

namespace gallery {

void add_furniture(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"desk", 3.2, 1.6, 0.4},
      {"arc_desk", 9.0, 4.0, 0.6, 0.0, 2.5},
      {"table", 4.0, 2.0, 0.4},
      {"bench", 2.8, 1.4, 0.3},
      {"chair", 1.8, 1.0, 0.4},
      {"office_chair", 2.0, 1.1, 0.5},
      {"cabinet", 2.4, 1.3, 0.5},
      {"bookshelf", 3.2, 1.6, 0.9},
      {"pedestal", 2.4, 1.3, 0.5},
      {"reception_counter", 4.2, 2.0, 0.5},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
