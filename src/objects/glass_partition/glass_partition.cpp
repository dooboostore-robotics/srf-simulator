#include "srf_simulator/objects/glass_partition/glass_partition.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

GlassPartition::GlassPartition(double length, double level, unsigned seed) : Solid(worn(make_parts(length, level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::Edge;
}

// seed 로 정하는 것: 틀 (없음 · 위아래 레일 · 위 레일만) · 기둥 간격 (1.0 · 1.2 · 1.6 m) · 중간 서리 띠 · 가운데 출입문 (손잡이 · 문틀)
std::vector<SolidPart> GlassPartition::make_parts(double length, double level, unsigned seed) {
  Variation v(seed);
  const int frame = v.pick(3);  // 0 틀 없음 (유리 죔쇠만) · 1 위아래 레일 · 2 위 레일만
  const double pitch = std::array<double, 3>{1.0, 1.2, 1.6}[static_cast<std::size_t>(v.pick(3))];
  const bool frost = v.chance(0.5), door = length >= 2.6 && v.chance(0.4);
  const Color alu{0.78, 0.8, 0.83};
  const Surface metal{"brushed_metal", 0.4, 0.7};
  const double z0 = frame == 0 ? 0.02 : 0.05, z1 = frame == 0 ? level - 0.02 : level - 0.05;
  std::vector<SolidPart> parts;
  const auto pane = [&](double x0, double x1) {  // 유리 한 장 (x0 ~ x1)
    parts.push_back(box((x0 + x1) / 2.0, 0, (x1 - x0) / 2.0, 0.006, z0, z1 - z0, {0.72, 0.84, 0.88}).with({"plastic_1", 0.3, 1.0}).rough(roughness::kGlass));
  };
  if (door) {
    const double dw = 0.9;  // 출입문 칸 (가운데)
    pane(-length / 2.0, -dw / 2.0);
    pane(dw / 2.0, length / 2.0);
    // 문짝 가장자리 (얇은 알루미늄 세로대) · 손잡이 (바깥쪽 세로 막대)
    parts.push_back(box(-dw / 2.0, 0, 0.012, 0.012, z0, z1 - z0, alu).with(metal).metal());
    parts.push_back(box(dw / 2.0, 0, 0.012, 0.012, z0, z1 - z0, alu).with(metal).metal());
    parts.push_back(cyl(dw / 2.0 - 0.06, -0.03, 0.012, level * 0.4, 0.7, alu, false).with(metal).metal());
  } else {
    pane(-length / 2.0, length / 2.0);
  }
  if (frost) {  // 서리 띠 (반투명 흰 막)
    parts.push_back(box(0, 0, length / 2.0, 0.008, level * 0.42, level * 0.12, {0.95, 0.96, 0.97}).with({"plastic_1", 0.3, 0.6, 0.55}));
  }
  for (double x = -length / 2.0; x <= length / 2.0 + 1e-6; x += pitch) {
    if (frame == 0) {  // 유리 죔쇠 (살짝 튀어나온 알루미늄 덩이 한 쌍)
      parts.push_back(box(x, 0, 0.03, 0.02, level * 0.5 - 0.03, 0.06, alu).with(metal).metal());
    } else {
      parts.push_back(cyl(x, 0, 0.02, 0.05, level - 0.05, alu).with(metal).metal());
    }
  }
  if (frame != 0) {
    parts.push_back(box(0, 0, length / 2.0, 0.03, level, 0.04, alu).with(metal).metal());
    if (frame == 1) parts.push_back(box(0, 0, length / 2.0, 0.03, 0.0, 0.05, alu).with(metal).metal());
  }
  return parts;
}

}  // namespace srf_simulator
