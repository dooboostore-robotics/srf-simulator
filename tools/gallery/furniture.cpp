#include "gallery/entry.hpp"

#include "srf_simulator/objects/arc_desk/arc_desk.hpp"
#include "srf_simulator/objects/barrel/barrel.hpp"
#include "srf_simulator/objects/bench/bench.hpp"
#include "srf_simulator/objects/bookshelf/bookshelf.hpp"
#include "srf_simulator/objects/cabinet/cabinet.hpp"
#include "srf_simulator/objects/chair/chair.hpp"
#include "srf_simulator/objects/desk/desk.hpp"
#include "srf_simulator/objects/office_chair/office_chair.hpp"
#include "srf_simulator/objects/pedestal/pedestal.hpp"
#include "srf_simulator/objects/reception_counter/reception_counter.hpp"
#include "srf_simulator/objects/table/table.hpp"

namespace gallery {

void add_furniture(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"desk", OBJ(Desk, 2.0, 0.8, std::array<double, 3>{0.95, 0.95, 0.94}, seed), 3.2, 1.6, 0.4},
      {"arc_desk", OBJ(ArcDesk, 5.0, 25.0, 155.0, 0.8, seed), 9.0, 4.0, 0.6, 0.0, 2.5},
      {"table", OBJ(Table, 2.8, 1.2, seed), 4.0, 2.0, 0.4},
      {"bench", OBJ(Bench, 1.6, 0.24, seed), 2.8, 1.4, 0.3},
      {"chair", OBJ(Chair, 0.18, 0.45, seed), 1.8, 1.0, 0.4},
      {"office_chair", OBJ(OfficeChair, 0.45, seed), 2.0, 1.1, 0.5},
      {"cabinet", OBJ(Cabinet, 0.6, 1.0, 1.0, seed), 2.4, 1.3, 0.5},
      {"bookshelf", OBJ(Bookshelf, 0.4, 0.8, 1.8, seed), 3.2, 1.6, 0.9},
      {"pedestal", OBJ(Pedestal, seed), 2.4, 1.3, 0.5},
      {"reception_counter", OBJ(ReceptionCounter, 3.0, 0.6, seed), 4.2, 2.0, 0.5},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
