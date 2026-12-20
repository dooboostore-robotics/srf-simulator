#include "srf_simulator/objects/poster_partition/poster_partition.hpp"

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

PosterPartition::PosterPartition(double length, double wall_height, unsigned seed)
    : Solid(worn(make_parts(length, wall_height, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> PosterPartition::make_parts(double length, double wall_height, unsigned seed) {
  Variation v(seed);
  constexpr double kThick = 0.05, kPoster = 0.4, kPosterHeight = 0.24;
  const double poster_x = length / 2.0 - 0.45;  // 포스터 가운데 (긴 끝에서 45 cm 안쪽)
  std::vector<SolidPart> parts{box(0, 0, length / 2.0, kThick / 2.0, 0.0, wall_height, v.shade({0.95, 0.92, 0.85}, 0.03)).with({"plaster_2", 1.5, 0.08})};
  for (const double side : {-1.0, 1.0}) {
    const double face = side * (kThick / 2.0 + 0.002);
    parts.push_back(box(0, face, length / 2.0, 0.002, 0.0, 0.10, {0.25, 0.3, 0.5}, false).with({"plastic_4", 0.4, 0.2}));  // 걸레받이 (남색)
    parts.push_back(mesh_part(image_quad(kPoster, kPosterHeight), poster_x, face, wall_height * 0.3, {1.0, 1.0, 1.0}, side > 0 ? 1.5707963267948966 : -1.5707963267948966)
                        .with({"poster.png", 1.0, 0.1}));
  }
  return parts;
}

}  // namespace srf_simulator
