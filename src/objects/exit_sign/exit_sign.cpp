#include "srf_simulator/objects/exit_sign/exit_sign.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

ExitSign::ExitSign(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::plastic()), 0) {
  contact_shadow_ = ContactShadow::None; emit_light(0, 0, level - 0.3, {0.3, 1.0, 0.45}, 0.4, 3.0); }

std::vector<SolidPart> ExitSign::make_parts(double level, unsigned seed) {
  Variation v(seed);
  const double tilt = v.uniform(-0.04, 0.04);
  SolidPart housing = mesh_part(srf_simulator::rounded_box(0.035, 0.18, 0.08, 0.008, 2), 0, 0, level - 0.16, {0.93, 0.93, 0.92}, tilt);
  // 양면 표지: 비상구 그림 (달려 나가는 사람 · 문 · 화살표, make_generated.py) 이 빛난다
  SolidPart face_a = mesh_part(image_quad(0.33, 0.124), 0.0365 * std::cos(tilt), 0.0365 * std::sin(tilt), level - 0.16, {1.0, 1.0, 1.0}, tilt).with({"exit_sign.png", 1.0, 0.3});
  SolidPart face_b = mesh_part(image_quad(0.33, 0.124), -0.0365 * std::cos(tilt), -0.0365 * std::sin(tilt), level - 0.16, {1.0, 1.0, 1.0}, tilt + 3.14159265358979).with({"exit_sign.png", 1.0, 0.3});
  face_a.emission = face_b.emission = 1.0;
  SolidPart rod = cyl(0, 0, 0.006, level - 0.08, 0.08, {0.8, 0.8, 0.82}, false);
  for (SolidPart* p : {&housing, &face_a, &face_b, &rod}) p->overhead = true;
  return {housing.with({"plastic_1", 0.2, 0.4}), face_a, face_b, rod.with({"metal_3", 0.05, 0.7})};
}

}  // namespace srf_simulator
