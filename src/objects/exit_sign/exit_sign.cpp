#include "srf_simulator/objects/exit_sign/exit_sign.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

ExitSign::ExitSign(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::plastic()), 0) {
  contact_shadow_ = ContactShadow::None;
  emit_light(0, 0, level - 0.3, {0.3, 1.0, 0.45}, 0.4, 3.0);
}

// seed 마다 모양: 매단 상자 · 양면 (앞뒤 그림) · 매단 상자 · 한면 (뒤는 흰 판) · 천장에 붙인 납작한 판 (아랫면에 그림, 줄 없음)
std::vector<SolidPart> ExitSign::make_parts(double level, unsigned seed) {
  Variation v(seed);
  const int shape = v.pick(3);
  const double tilt = v.uniform(-0.04, 0.04);
  const double depth = v.chance(0.5) ? 0.035 : 0.05, face_off = depth + 0.0015;  // 상자 두께 (seed)
  const bool mirror = v.chance(0.5);  // 한면 표지를 뒤집어 붙인다 (화살표 방향이 반대)
  const Color white{0.93, 0.93, 0.92};
  std::vector<SolidPart> parts;
  if (shape == 2) {  // 납작한 판: 흰 얇은 상자 (천장에 붙는다), 그림은 아랫면
    SolidPart housing = box(0, 0, 0.18, 0.06, level - 0.04, 0.04, white, false, 0.0, true);  // 흰 얇은 상자 (천장 아래 4 cm)
    SolidPart face = mesh_part(image_flat(0.124, 0.33, false), 0, 0, level - 0.04, {1.0, 1.0, 1.0}, 0.0).with({"exit_sign.png", 1.0, 0.3}).rough(roughness::kPlastic);
    face.overhead = true;
    face.emission = 1.0;
    parts = {housing.with({"plastic_1", 0.2, 0.4}), face};
    return parts;
  }
  // 매다는 상자 (두께 0.07, 높이 0.16) — 한면이면 그림 쪽이 더 얇다
  SolidPart housing = box(0, 0, depth, 0.18, level - 0.24, 0.16, white, false, tilt, true);  // 매단 상자 (깊이 seed)
  // 양면 표지: 비상구 그림 (달려 나가는 사람 · 문 · 화살표, make_generated.py) 이 빛난다
  SolidPart face_a = mesh_part(image_quad(0.33, 0.124), face_off * std::cos(tilt), face_off * std::sin(tilt), level - 0.16, {1.0, 1.0, 1.0}, tilt).with({"exit_sign.png", 1.0, 0.3}).rough(roughness::kPlastic);
  face_a.emission = 1.0;
  SolidPart rod = cyl(0, 0, 0.006, level - 0.08, 0.08, {0.8, 0.8, 0.82}, false);
  if (shape == 0) {
    SolidPart face_b = mesh_part(image_quad(0.33, 0.124), -face_off * std::cos(tilt), -face_off * std::sin(tilt), level - 0.16, {1.0, 1.0, 1.0}, tilt + 3.14159265358979).with({"exit_sign.png", 1.0, 0.3}).rough(roughness::kPlastic);
    face_b.emission = 1.0;
    for (SolidPart* p : {&housing, &face_a, &face_b, &rod}) p->overhead = true;
    return {housing.with({"plastic_1", 0.2, 0.4}), face_a, face_b, rod.with({"metal_3", 0.05, 0.7}).metal()};
  }
  // 한면: 뒤는 흰 판 (그림 없음), 그림 쪽 상자 면에만 붙는다
  SolidPart back = mesh_part(srf_simulator::rounded_box(0.012, 0.18, 0.08, 0.008, 2), -depth * std::cos(tilt), -depth * std::sin(tilt), level - 0.16, {0.85, 0.85, 0.84}, tilt);
  if (mirror) {  // 뒤집어 붙인 그림 (화살표가 반대로 — 같은 면을 돌려 붙인다)
    face_a = mesh_part(image_quad(0.33, 0.124), face_off * std::cos(tilt), face_off * std::sin(tilt), level - 0.16, {1.0, 1.0, 1.0}, tilt + 3.14159265358979).with({"exit_sign.png", 1.0, 0.3}).rough(roughness::kPlastic);
    face_a.emission = 1.0;
  }
  for (SolidPart* p : {&housing, &face_a, &back, &rod}) p->overhead = true;
  return {housing.with({"plastic_1", 0.2, 0.4}), face_a, back.with({"plastic_1", 0.2, 0.4}), rod.with({"metal_3", 0.05, 0.7}).metal()};
}

}  // namespace srf_simulator
