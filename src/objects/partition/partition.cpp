#include "srf_simulator/objects/partition/partition.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

Partition::Partition(double length, unsigned seed) : Solid(worn(make_parts(length, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::Edge;
}

// seed 로 정하는 것: 판 재질 (직물 · 나무 · 흰 멜라민) · 판 수 (1 · 2 장) · 윗 테 (둥근 캡슐 · 평평한 덮개 · 없음) · 발 (양끝 발 · 긴 받침대 · 없음) · 높이 (1.3 · 1.15 m)
std::vector<SolidPart> Partition::make_parts(double length, unsigned seed) {
  Variation v(seed);
  const int panel = v.pick(3);  // 0 직물 · 1 나무 · 2 흰 멜라민
  const int panels = v.pick(2) + 1;
  const int top = v.pick(3);    // 0 둥근 캡슐 테 · 1 평평한 덮개 · 2 없음
  const int feet = v.pick(3);   // 0 양끝 발 · 1 긴 받침대 · 2 없음
  const double kHeight = v.chance(0.5) ? 1.3 : 1.15;
  const Color frame{0.78, 0.8, 0.83};
  const Surface metal{"brushed_metal", 0.4, 0.7};
  std::vector<SolidPart> parts;
  // 판: 1 장 또는 가운데 얇은 틈을 두고 2 장
  const double gap = panels == 2 ? 0.04 : 0.0;
  const Surface face = panel == 0   ? Surface{"mesh_fabric", 0.35, 0.05}
                       : panel == 1 ? Surface{v.material("wood", {1, 2, 3, 4}), 0.8, 0.3}
                                    : Surface{"plastic_1", 0.4, 0.4};
  const Color face_color = panel == 0 ? Color{0.48, 0.56, 0.66} : panel == 1 ? v.shade({0.75, 0.6, 0.45}, 0.04) : Color{0.95, 0.95, 0.93};
  fittings::Pile piping, rails, feet_pads;
  for (int i = 0; i < panels; ++i) {
    const double x0 = -length / 2.0 + 0.02, x1 = length / 2.0 - 0.02;
    const double a = panels == 1 ? x0 : x0 + (x1 - x0) * i / 2.0 + (i == 1 ? gap / 2.0 : 0.0);
    const double b = panels == 1 ? x1 : x0 + (x1 - x0) * (i + 1) / 2.0 - (i == 0 ? gap / 2.0 : 0.0);
    fittings::board(parts, box((a + b) / 2.0, 0, (b - a) / 2.0, 0.025, 0.05, kHeight - 0.07, face_color).with(face), panel == 0 ? 0.012 : 0.003);
    if (panel == 0) {  // 직물: 둘레 파이핑
      for (const double side : {-1.0, 1.0}) {
        const double x = (a + b) / 2.0, w = (b - a) / 2.0 - 0.012, z0 = 0.062, z1 = kHeight - 0.032;
        piping.add(fittings::tube({{x - w, side * 0.022, z0}, {x + w, side * 0.022, z0}}, 0.004, 6)).add(fittings::tube({{x - w, side * 0.022, z1}, {x + w, side * 0.022, z1}}, 0.004, 6));
        for (const double end : {-1.0, 1.0}) piping.add(fittings::tube({{x + end * w, side * 0.022, z0}, {x + end * w, side * 0.022, z1}}, 0.004, 6));
      }
    }
  }
  if (panel == 0) parts.push_back(piping.part({0.3, 0.36, 0.44}, {"mesh_fabric", 0.1, 0.05}));
  rails.add(fittings::bar({-length / 2.0 + 0.03, 0, 0.045}, {length / 2.0 - 0.03, 0, 0.045}, 0.02, 0.008));  // 아래 레일
  if (panels == 2) rails.add(rounded_box(0.012, 0.018, (kHeight - 0.08) / 2.0, 0.003, 1), 0, 0, (kHeight - 0.02) / 2.0);  // 두 판 사이 기둥
  for (const double end : {-1.0, 1.0}) {  // 기둥의 이음쇠 · 마개
    const double x = end * (length / 2.0 - 0.02);
    for (const double z : {0.25, 0.5 * kHeight, kHeight - 0.25}) rails.add(lathe({{0.022, 0.0}, {0.025, 0.002}, {0.025, 0.028}, {0.022, 0.03}}, 18), x, 0, z);
    rails.add(lathe({{0.023, 0.0}, {0.023, 0.006}, {0.015, 0.012}, {0.0, 0.014}}, 18), x, 0, kHeight - 0.021);
    for (const double side : {-1.0, 1.0}) feet_pads.add(lathe({{0.016, 0.0}, {0.016, 0.006}, {0.0, 0.006}}, 14), feet == 1 ? 0.85 * x : x, side * 0.15, 0.0);
  }
  parts.push_back(rails.part(frame, metal).metal());
  if (feet != 2) parts.push_back(feet_pads.part({0.08, 0.08, 0.08}, {"rubber", 0.1, 0.1}));
  if (top == 0) {
    parts.push_back(lying(SolidShape::Capsule, 0, 0, kHeight - 0.02, 0.022, length, 0.0, frame).with(metal).metal());
  } else if (top == 1) {
    fittings::board(parts, box(0, 0, length / 2.0, 0.03, kHeight - 0.03, 0.03, {0.85, 0.84, 0.82}).with({"plastic_4", 0.4, 0.3}), 0.006);
  }
  parts.push_back(cyl(-length / 2.0 + 0.02, 0, 0.022, 0.0, kHeight - 0.02, frame).with(metal).metal());
  parts.push_back(cyl(length / 2.0 - 0.02, 0, 0.022, 0.0, kHeight - 0.02, frame).with(metal).metal());
  if (feet == 0) {
    fittings::board(parts, box(-length / 2.0 + 0.02, 0, 0.03, 0.18, 0.0, 0.03, {0.3, 0.3, 0.32}).with({"plastic_4", 0.3, 0.4}), 0.01);
    fittings::board(parts, box(length / 2.0 - 0.02, 0, 0.03, 0.18, 0.0, 0.03, {0.3, 0.3, 0.32}).with({"plastic_4", 0.3, 0.4}), 0.01);
  } else if (feet == 1) {  // 긴 받침대 (양끝 발을 잇는 판)
    fittings::board(parts, box(0, 0, length / 2.0 - 0.1, 0.18, 0.0, 0.03, {0.3, 0.3, 0.32}).with({"plastic_4", 0.3, 0.4}), 0.01);
  }
  return parts;
}

}  // namespace srf_simulator
