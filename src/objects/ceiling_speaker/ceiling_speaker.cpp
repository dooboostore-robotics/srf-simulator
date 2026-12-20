#include "srf_simulator/objects/ceiling_speaker/ceiling_speaker.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

CeilingSpeaker::CeilingSpeaker(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

// seed 마다 모양: 둥근 스피커 · 정사각 스피커 (둥근 모서리 판) — 그릴 무늬: 점 (타공) · 동심 고리 · 십자 살
std::vector<SolidPart> CeilingSpeaker::make_parts(double level, unsigned seed) {
  Variation v(seed);
  const bool round = v.chance(0.5);
  const int grille = v.pick(3);
  const bool bezel = v.chance(0.5);
  const Color face{0.93, 0.93, 0.92};
  std::vector<SolidPart> parts;
  if (round) {
    SolidPart rim = mesh_part(srf_simulator::lathe({{0.0, -0.006}, {0.1, -0.006}, {0.11, -0.002}, {0.11, 0.0}, {0.0, 0.0}}, 36), 0, 0, level, v.shade(face, 0.04));
    SolidPart mesh = mesh_part(srf_simulator::lathe({{0.0, -0.012}, {0.09, -0.008}, {0.0, -0.008}}, 36), 0, 0, level, {0.88, 0.88, 0.88});
    rim.overhead = mesh.overhead = true;
    parts = {rim.with({"plastic_1", 0.1, 0.35}), mesh.with({"metal_2", 0.03, 0.4})};
    if (grille == 1) {  // 동심 고리: 그릴 위에 어두운 고리 둘
      for (const double r : {0.06, 0.03}) {
        SolidPart ring = mesh_part(srf_simulator::lathe({{r, -0.014}, {r + 0.006, -0.014}, {r + 0.006, -0.012}, {r, -0.012}}, 36), 0, 0, level, {0.45, 0.45, 0.47});
        ring.overhead = true;
        parts.push_back(ring);
      }
    }
  } else {
    SolidPart rim = mesh_part(srf_simulator::rounded_box(0.1, 0.1, 0.006, 0.012, 3), 0, 0, level - 0.006, v.shade(face, 0.04));
    SolidPart mesh = mesh_part(srf_simulator::rounded_box(0.085, 0.085, 0.006, 0.006, 2), 0, 0, level - 0.012, {0.88, 0.88, 0.88});
    rim.overhead = mesh.overhead = true;
    parts = {rim.with({"plastic_1", 0.1, 0.35}), mesh.with({"metal_2", 0.03, 0.4})};
    if (grille == 1) {  // 십자 살: 그릴 위에 가로 · 세로 살 하나씩
      for (const double yaw : {0.0, 1.5707963267948966}) {
        SolidPart bar = box(0, 0, 0.085, 0.006, level - 0.02, 0.008, {0.5, 0.5, 0.52}, false, yaw, true);
        parts.push_back(bar);
      }
    }
  }
  if (grille == 2) {  // 점 타공: 그릴 가운데에 작은 어두운 점 (두 겹이 아니라 한 점 — 자리만 보인다)
    parts.push_back(cyl(0, 0, 0.012, level - 0.016, 0.004, {0.3, 0.3, 0.32}, false, true));
  }
  if (bezel) {  // 바깥 테 (얇은 고리): 덮개 둘레에 한 겹 더 (둥근 · 정사각 모두)
    SolidPart ring = round ? mesh_part(srf_simulator::lathe({{0.1, -0.003}, {0.12, -0.003}, {0.12, -0.001}, {0.1, -0.001}}, 36), 0, 0, level, {0.7, 0.7, 0.7})
                           : mesh_part(srf_simulator::rounded_box(0.12, 0.12, 0.002, 0.004, 2), 0, 0, level - 0.002, {0.7, 0.7, 0.7});
    ring.overhead = true;
    parts.push_back(ring.with({"metal_2", 0.03, 0.4}));
  }
  return parts;
}

}  // namespace srf_simulator
