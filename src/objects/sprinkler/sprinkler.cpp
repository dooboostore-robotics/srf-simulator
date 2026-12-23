#include "srf_simulator/objects/sprinkler/sprinkler.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

Sprinkler::Sprinkler(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::metal()), 0) {
  contact_shadow_ = ContactShadow::None;
}

// seed 마다 모양: 천장에 바로 붙는 헤드 (위로 올라간 받침) · 아래로 늘어진 헤드 (파이프가 내려온다) · 천장에 묻힌 헤드 (덮개 판만 보인다).
//   유리구 색 (빨강 · 노랑) 과 황동 · 크롬 마감도 seed 로 고른다
std::vector<SolidPart> Sprinkler::make_parts(double level, unsigned seed) {
  Variation v(seed);
  const int shape = v.pick(3);
  const Color brass = v.shade({0.85, 0.72, 0.4}, 0.1);
  const Color bulb_color = v.chance(0.5) ? Color{0.9, 0.1, 0.08} : Color{0.95, 0.8, 0.1};
  const bool cover = v.chance(0.5);  // 천장 위 덮개 판 (지름 0.05)
  const bool cage = v.chance(0.5);   // 보호 고리 (디플렉터 둘레)
  const double drop = v.chance(0.5) ? 0.09 : 0.13;  // 늘어진 헤드의 파이프 길이
  const double bulb_r = v.chance(0.5) ? 0.004 : 0.006;  // 유리구 크기
  std::vector<SolidPart> parts;
  if (shape == 2) {  // 묻힌 헤드: 흰 덮개 판 (가운데 작은 구멍), 그 밑 유리구만 보인다
    SolidPart cover = mesh_part(srf_simulator::lathe({{0.0, -0.004}, {0.045, -0.004}, {0.045, 0.0}, {0.0, 0.0}}, 28), 0, 0, level, {0.95, 0.95, 0.94});
    cover.overhead = true;
    parts.push_back(cover.with({"plastic_1", 0.1, 0.3}));
    parts.push_back(sphere(0, 0, bulb_r, level - 0.012, bulb_color, false).rough(roughness::kGlass));
    for (auto& p : parts) p.overhead = true;
    return parts;
  }
  if (cover && shape != 2) {
    SolidPart plate = cyl(0, 0, 0.05, level - 0.003, 0.003, {0.93, 0.93, 0.92}, false, true);
    parts.push_back(plate.with({"plastic_1", 0.1, 0.3}));
  }
  SolidPart rose = mesh_part(srf_simulator::lathe({{0.0, -0.008}, {0.035, -0.006}, {0.04, 0.0}, {0.0, 0.0}}, 24), 0, 0, level, {0.92, 0.92, 0.9});
  rose.overhead = true;
  parts.push_back(rose.with({"plastic_1", 0.1, 0.3}));
  if (shape == 0) {  // 위로 올라간 헤드: 받침 · 유리구 · 디플렉터 (천장 위)
    SolidPart head = mesh_part(srf_simulator::lathe({{0.008, -0.04}, {0.012, -0.035}, {0.01, -0.012}, {0.014, -0.008}, {0.0, -0.008}}, 16), 0, 0, level, brass);
    SolidPart deflector = mesh_part(srf_simulator::lathe({{0.0, -0.048}, {0.018, -0.046}, {0.018, -0.044}, {0.0, -0.042}}, 20), 0, 0, level, brass);
    head.overhead = deflector.overhead = true;
    parts.push_back(head.with({"metal_3", 0.05, 0.8}).metal());
    parts.push_back(deflector.with({"metal_3", 0.05, 0.8}).metal());
    parts.push_back(sphere(0, 0, bulb_r, level - 0.025, bulb_color, false).rough(roughness::kGlass));
  } else {  // 늘어진 헤드: 파이프 (얇은 기둥) 가 천장에서 내려와 아래 디플렉터 · 유리구
    parts.push_back(cyl(0, 0, 0.008, level - drop, drop - 0.008, brass, false, true).with({"metal_3", 0.05, 0.8}).metal());
    SolidPart head = mesh_part(srf_simulator::lathe({{0.0, -0.02}, {0.01, -0.02}, {0.01, -0.005}, {0.0, 0.0}}, 16), 0, 0, level - drop, brass);
    SolidPart deflector = mesh_part(srf_simulator::lathe({{0.0, -0.005}, {0.022, -0.012}, {0.022, -0.009}, {0.0, -0.001}}, 20), 0, 0, level - drop - 0.012, brass);
    head.overhead = deflector.overhead = true;
    parts.push_back(head.with({"metal_3", 0.05, 0.8}).metal());
    parts.push_back(deflector.with({"metal_3", 0.05, 0.8}).metal());
    parts.push_back(sphere(0, 0, bulb_r, level - drop + 0.012, bulb_color, false).rough(roughness::kGlass));
  }
  if (cage && shape != 2) {  // 보호 고리: 디플렉터 둘레를 감싸는 얇은 고리
    const double zc = shape == 0 ? level - 0.05 : level - drop - 0.02;
    SolidPart ring = mesh_part(srf_simulator::lathe({{0.024, -0.02}, {0.026, -0.02}, {0.026, 0.0}, {0.024, 0.0}}, 20), 0, 0, zc, {0.75, 0.75, 0.76});
    parts.push_back(ring.with({"metal_3", 0.05, 0.8}).metal());
  }
  for (auto& p : parts) p.overhead = true;
  return parts;
}

}  // namespace srf_simulator
