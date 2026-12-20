#include "srf_simulator/objects/pendant_light/pendant_light.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

namespace {

// 모양 · 높이 · 기울기 · 켜짐: 생성자 (빛) 와 만드는 쪽 (겉모양) 이 같은 seed 로 같은 답을 얻는다
struct Plan {
  int shape;  // 0 긴 바 (와이어 둘) · 1 둥근 갓 · 2 유리 공 · 3 원뿔 갓 (와이어 하나, 가운데)
  bool on;
  double z;   // 갓 윗면 높이 (천장에서 매달린 자리)
  double tilt;
};

Plan plan_for(double level, double hang, unsigned seed) {
  Variation v(seed);
  Plan p{};
  p.shape = v.pick(4);
  p.z = level - v.jitter(hang, 0.05);
  p.tilt = v.uniform(-0.02, 0.02);
  p.on = v.chance(0.9);
  return p;
}

}  // namespace

PendantLight::PendantLight(double length, double level, double hang, unsigned seed) : Solid(worn(make_parts(length, level, hang, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
  const Plan p = plan_for(level, hang, seed);
  if (!p.on) return;
  if (p.shape == 0) {
    emit_light(-length * 0.25, 0, p.z - 0.1, {1.0, 0.97, 0.9}, 2.5, 5.0);
    emit_light(length * 0.25, 0, p.z - 0.1, {1.0, 0.97, 0.9}, 2.5, 5.0);
  } else {
    emit_light(0, 0, p.z - 0.1, {1.0, 0.97, 0.9}, 2.5, 5.0);
  }
}

std::vector<SolidPart> PendantLight::make_parts(double length, double level, double hang, unsigned seed) {
  const Plan p = plan_for(level, hang, seed);
  const double z = p.z, tilt = p.tilt;
  const Color glow{1.0, 0.98, 0.94};
  const Color steel{0.25, 0.25, 0.27};
  std::vector<SolidPart> parts;
  if (p.shape == 0) {  // 긴 바: 둥근 알루미늄 몸통 + 아래 확산판 + 와이어 둘 · 마운트 둘
    SolidPart body = mesh_part(srf_simulator::sweep({{-length / 2.0, 0, z}, {length / 2.0, 0, z + tilt * length}}, srf_simulator::rounded_rect_section(0.04, 0.025, 0.018, 4), {0, 0, 1}),
                               0, 0, 0, steel);
    SolidPart diffuser = mesh_part(srf_simulator::sweep({{-length / 2.0 + 0.01, 0, z - 0.024}, {length / 2.0 - 0.01, 0, z - 0.024 + tilt * length}},
                                                        srf_simulator::rounded_rect_section(0.032, 0.003, 0.002, 2), {0, 0, 1}),
                                   0, 0, 0, glow);
    diffuser.emission = p.on ? 1.0 : 0.0;
    parts = {body.with({"metal_3", 0.3, 0.6}), diffuser};
    for (const double sx : {-1.0, 1.0}) {
      SolidPart wire = cyl(sx * length * 0.4, 0, 0.0015, z + 0.025, level - z - 0.025, {0.3, 0.3, 0.3}, false);
      SolidPart mount = mesh_part(srf_simulator::lathe({{0.0, -0.01}, {0.035, -0.01}, {0.035, 0.0}, {0.0, 0.0}}, 20), sx * length * 0.4, 0, level, steel);
      parts.push_back(wire.with({"rubber", 0.05, 0.3}));
      parts.push_back(mount.with({"plastic_3", 0.1, 0.4}));
    }
  } else {
    const double r = length * 0.3;  // 둥근 갓 지름 = 긴 바 길이의 0.6 (발자국 안)
    SolidPart cord = cyl(0, 0, 0.0015, z + 0.025, level - z - 0.025, {0.3, 0.3, 0.3}, false);
    parts.push_back(cord.with({"rubber", 0.05, 0.3}));
    SolidPart mount = mesh_part(srf_simulator::lathe({{0.0, -0.01}, {0.03, -0.01}, {0.03, 0.0}, {0.0, 0.0}}, 20), 0, 0, level, steel);
    parts.push_back(mount.with({"plastic_3", 0.1, 0.4}));
    if (p.shape == 1) {  // 둥근 갓 (돔): 바깥 곡면 · 가운데 빛나는 원판
      SolidPart shade = mesh_part(srf_simulator::lathe({{0.0, 0.0}, {r * 0.35, -0.02}, {r * 0.7, -0.06}, {r, -0.11}, {r * 0.96, -0.115}, {r * 0.6, -0.07}, {0.0, -0.04}}, 40), 0, 0, z, steel);
      SolidPart lamp = cyl(0, 0, r * 0.6, z - 0.112, 0.004, glow, false, true);
      lamp.emission = p.on ? 1.0 : 0.0;
      parts.push_back(shade.with({"metal_3", 0.3, 0.6}));
      parts.push_back(lamp);
    } else if (p.shape == 2) {  // 유리 공: 갓 받침 위에 매달린 흰 유리구
      SolidPart globe = sphere(0, 0, r * 0.8, z - r * 0.8 - 0.02, glow, false);
      globe.emission = p.on ? 0.8 : 0.0;
      globe.overhead = true;
      parts.push_back(globe);
    } else {  // 원뿔 갓: 위가 좁고 아래가 넓은 금속 갓 + 아래 빛나는 원판
      SolidPart shade = mesh_part(srf_simulator::lathe({{0.03, 0.0}, {r, -0.12}, {r * 0.92, -0.12}, {0.03, -0.01}}, 40), 0, 0, z, steel);
      SolidPart lamp = cyl(0, 0, r * 0.9, z - 0.122, 0.004, glow, false, true);
      lamp.emission = p.on ? 1.0 : 0.0;
      parts.push_back(shade.with({"metal_3", 0.3, 0.6}));
      parts.push_back(lamp);
    }
  }
  for (auto& part : parts) part.overhead = true;
  return parts;
}

}  // namespace srf_simulator
