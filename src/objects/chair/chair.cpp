#include "srf_simulator/objects/chair/chair.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Chair::Chair(double chair_radius, double seat_height, unsigned seed) : Solid(worn(make_parts(chair_radius, seat_height), seed, Wear::furniture()), 5.0) {}

std::vector<SolidPart> Chair::make_parts(double chair_radius, double seat_height) {
  const double s = chair_radius * 1.15;
  const Color oak{0.85, 0.63, 0.42}, iron{0.1, 0.1, 0.11};
  std::vector<SolidPart> parts{box(0, 0, s, s, seat_height - 0.03, 0.03, oak).with({"wood", 0.5, 0.35})};
  for (const double sx : {-1.0, 1.0}) {
    for (const double sy : {-1.0, 1.0}) parts.push_back(cyl(sx * (s - 0.03), sy * (s - 0.03), 0.013, 0.0, seat_height - 0.03, iron).with({"plastic_1", 0.3, 0.5}));
  }
  for (const double sy : {-1.0, 1.0}) parts.push_back(cyl(-s + 0.03, sy * (s - 0.03), 0.012, seat_height, 0.4, iron).with({"plastic_1", 0.3, 0.5}));
  parts.push_back(box(-s + 0.03, 0, 0.012, s, seat_height + 0.22, 0.16, oak).with({"wood", 0.5, 0.35}));
  return parts;
}

}  // namespace srf_simulator
