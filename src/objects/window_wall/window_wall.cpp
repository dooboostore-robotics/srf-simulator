#include "srf_simulator/objects/window_wall/window_wall.hpp"

#include "srf_simulator/objects/solid/wear.hpp"


namespace srf_simulator {

WindowWall::WindowWall(double length, double level, unsigned seed) : Solid(worn(make_parts(length, level), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> WindowWall::make_parts(double length, double level) {
  std::vector<SolidPart> parts;
  parts.push_back(box(0, 0, length / 2.0, 0.015, 0.0, level, {0.72, 0.85, 0.97}).with({"plastic_1", 0.3, 1.0}));  // 유리 (강한 광택) — 바깥 낮 하늘빛으로 빛난다
  parts.back().emission = 0.7;
  for (double x = -length / 2.0; x <= length / 2.0 + 1e-6; x += 1.4) parts.push_back(box(x, 0, 0.04, 0.05, 0.0, level, {0.82, 0.83, 0.85}).with({"brushed_metal", 0.6, 0.7}));  // 멀리언
  parts.push_back(box(0, 0, length / 2.0, 0.05, 0.0, 0.08, {0.82, 0.83, 0.85}).with({"brushed_metal", 0.6, 0.7}));
  parts.push_back(box(0, 0, length / 2.0, 0.05, level - 0.08, 0.08, {0.82, 0.83, 0.85}, true, 0.0, true).with({"brushed_metal", 0.6, 0.7}));
  // 롤 블라인드 (주황 천): 위 롤 통 · 내려온 천 · 아래 무게 막대. 칸마다 내린 길이가 다르다
  int pane = 0;
  for (double x = -length / 2.0 + 0.7; x < length / 2.0; x += 1.4, ++pane) {
    const double drop = 0.6 + 0.9 * ((pane * 37) % 10) / 9.0;  // 0.6 ~ 1.5 m
    parts.push_back(lying(SolidShape::Cylinder, x, -0.06, level - 0.13, 0.025, 1.26, 1.5707963267948966, {0.9, 0.9, 0.9}, false).with({"plastic_3", 0.2, 0.4}));
    parts.push_back(box(x, -0.06, 0.62, 0.003, level - 0.15 - drop, drop, {0.95, 0.5, 0.18}, false).with({"fabric_light", 0.25, 0.0}));
    parts.push_back(box(x, -0.06, 0.62, 0.008, level - 0.17 - drop, 0.02, {0.85, 0.86, 0.88}, false).with({"brushed_metal", 0.2, 0.6}));
  }
  return parts;
}

}  // namespace srf_simulator
