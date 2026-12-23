#include "srf_simulator/objects/partition/partition.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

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
  for (int i = 0; i < panels; ++i) {
    const double x0 = -length / 2.0 + 0.02, x1 = length / 2.0 - 0.02;
    const double a = panels == 1 ? x0 : x0 + (x1 - x0) * i / 2.0 + (i == 1 ? gap / 2.0 : 0.0);
    const double b = panels == 1 ? x1 : x0 + (x1 - x0) * (i + 1) / 2.0 - (i == 0 ? gap / 2.0 : 0.0);
    parts.push_back(box((a + b) / 2.0, 0, (b - a) / 2.0, 0.025, 0.05, kHeight - 0.07, face_color).with(face));
  }
  if (top == 0) {
    parts.push_back(lying(SolidShape::Capsule, 0, 0, kHeight - 0.02, 0.022, length, 0.0, frame).with(metal).metal());
  } else if (top == 1) {
    parts.push_back(box(0, 0, length / 2.0, 0.03, kHeight - 0.03, 0.03, {0.85, 0.84, 0.82}).with({"plastic_1", 0.4, 0.3}));
  }
  parts.push_back(cyl(-length / 2.0 + 0.02, 0, 0.022, 0.0, kHeight - 0.02, frame).with(metal).metal());
  parts.push_back(cyl(length / 2.0 - 0.02, 0, 0.022, 0.0, kHeight - 0.02, frame).with(metal).metal());
  if (feet == 0) {
    parts.push_back(box(-length / 2.0 + 0.02, 0, 0.03, 0.18, 0.0, 0.03, {0.3, 0.3, 0.32}).with({"plastic_1", 0.3, 0.4}));
    parts.push_back(box(length / 2.0 - 0.02, 0, 0.03, 0.18, 0.0, 0.03, {0.3, 0.3, 0.32}).with({"plastic_1", 0.3, 0.4}));
  } else if (feet == 1) {  // 긴 받침대 (양끝 발을 잇는 판)
    parts.push_back(box(0, 0, length / 2.0 - 0.1, 0.18, 0.0, 0.03, {0.3, 0.3, 0.32}).with({"plastic_1", 0.3, 0.4}));
  }
  return parts;
}

}  // namespace srf_simulator
