#include "srf_simulator/objects/floor_tape/floor_tape.hpp"

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

FloorTape::FloorTape(double width, double depth, unsigned seed, double strip) : Solid(make_parts(width, depth, seed, strip), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> FloorTape::make_parts(double width, double depth, unsigned seed, double strip) {
  Variation v(seed);  // 그림을 안 정하면 Solid 가 밋밋한 플라스틱 질감을 깐다 (색만 곱한다)
  const auto color = v.shade({0.46, 0.45, 0.38}, 0.03);
  const double z0 = 0.0006, h = 0.0008;  // 두께 0.8 mm, 윗면 1 mm
  const auto strip_part = [&](double cx, double cy, double sx, double sy) {
    SolidPart part = box(cx, cy, sx / 2.0, sy / 2.0, z0, h, color, false);
    part.sensed = false;  // 그리기만
    return part;
  };
  return {
      strip_part(width / 2.0, 0.0, width, strip),
      strip_part(width / 2.0, depth, width, strip),
      strip_part(0.0, depth / 2.0, strip, depth),
      strip_part(width, depth / 2.0, strip, depth),
  };
}

}  // namespace srf_simulator
