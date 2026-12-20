#include "srf_simulator/objects/reception_counter/reception_counter.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


ReceptionCounter::ReceptionCounter(double length, double depth, unsigned seed) : Solid(worn(make_parts(length, depth, seed), seed, Wear::furniture()), 80.0) {}

// seed 마다 고르는 구조: 일자 · L 자 (같은 바운딩 박스 안) · 모서리 둥글기 · 상판 · 앞면 (−y) 발자국
std::vector<SolidPart> ReceptionCounter::make_parts(double length, double depth, unsigned seed) {
  Variation v(seed);
  const Color white = v.shade({0.96, 0.96, 0.95}, 0.03), wood = v.shade({1.0, 0.92, 0.85}, 0.05);
  // 평면 (일자 · 왼쪽 날개 L · 오른쪽 날개 L · U 자) × 모서리 둥글기를 seed % 8 로 돌려 8 seed 가 모두 다른 실루엣이 되게 한다
  const int combo = static_cast<int>(seed % 8);
  const int plan = combo % 4;
  const double radius = combo / 4 == 0 ? 0.03 : 0.12;
  const double hz = 0.525;
  // 몸통 조각 (가운데 x, y · 반폭 hx, hy): 일자는 한 조각, L 자는 뒤쪽 긴 조각 + 왼쪽 (−x) 끝의 앞으로 나온 날개
  struct Piece { double x, y, hx, hy; };
  std::vector<Piece> pieces{{0, 0, length / 2.0, depth / 2.0}};
  if (plan == 1) pieces = {{0, depth / 4.0, length / 2.0, depth / 4.0}, {-length / 2.0 + depth / 4.0, 0, depth / 4.0, depth / 2.0}};
  if (plan == 2) pieces = {{0, depth / 4.0, length / 2.0, depth / 4.0}, {length / 2.0 - depth / 4.0, 0, depth / 4.0, depth / 2.0}};
  if (plan == 3) pieces = {{0, depth / 4.0, length / 2.0, depth / 4.0}, {-length / 2.0 + depth / 4.0, 0, depth / 4.0, depth / 2.0}, {length / 2.0 - depth / 4.0, 0, depth / 4.0, depth / 2.0}};
  std::vector<SolidPart> parts;
  for (const auto& p : pieces) {
    parts.push_back(mesh_part(srf_simulator::rounded_box(p.hx, p.hy, hz, radius, 4), p.x, p.y, hz, white).with({"plastic", 1.0, 0.3}));
    parts.push_back(hidden(box(p.x, p.y, p.hx, p.hy, 0.0, 1.09, white)));
    parts.push_back(mesh_part(srf_simulator::rounded_box(p.hx + 0.008, p.hy + 0.008, 0.02, 0.008, 3), p.x, p.y, 1.07, wood).with({v.material("wood", {1, 2, 3, 4}), 1.0, 0.45}));
  }
  for (int i = 0, n = v.pick(3); i < n; ++i) {  // 앞면 (−y) 발에 차인 자국
    parts.push_back(box(v.uniform(-length / 2.0 + 0.2, length / 2.0 - 0.2), -depth / 2.0 - 0.0005, v.uniform(0.02, 0.07), 0.0006, v.uniform(0.05, 0.25), v.uniform(0.01, 0.04),
                        {0.6, 0.6, 0.6}, false));
  }
  return parts;
}

}  // namespace srf_simulator
