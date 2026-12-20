#include "srf_simulator/objects/tower_block/tower_block.hpp"

#include <algorithm>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

namespace {
// 몸통 한 덩이 (가운데 cx · cy, 반폭 hx · hy, 바닥 z0 · 높이 h): 창 벽 + (바닥이면) 1층 어두운 띠 + (rail) 옥상 난간 네 면 + 실외기
void add_storey(std::vector<SolidPart>& parts, double cx, double cy, double hx, double hy, double z0, double h, Variation& v, bool rail) {
  parts.push_back(box(cx, cy, hx, hy, z0, h, v.shade({0.9, 0.9, 0.9}, 0.04)).with({"window_facade.png", 0.5, 0.05}));
  if (z0 == 0.0) parts.push_back(box(cx, cy, hx + 0.004, hy + 0.004, 0.0, 0.3, {0.25, 0.25, 0.28}, false).with({"concrete_3", 1.0, 0.05}));  // 1층 (어두운 받침)
  const double top = z0 + h;
  if (rail) {  // 옥상 난간: 네 면 얇은 벽 (안쪽은 비어 있다)
    const double t = 0.012, rh = 0.22;
    const Color c = v.shade({0.7, 0.7, 0.72}, 0.03);
    parts.push_back(box(cx, cy + hy - t, hx, t, top, rh, c, false).with({"concrete_1", 1.0, 0.05}));
    parts.push_back(box(cx, cy - hy + t, hx, t, top, rh, c, false).with({"concrete_1", 1.0, 0.05}));
    parts.push_back(box(cx + hx - t, cy, t, hy, top, rh, c, false).with({"concrete_1", 1.0, 0.05}));
    parts.push_back(box(cx - hx + t, cy, t, hy, top, rh, c, false).with({"concrete_1", 1.0, 0.05}));
  }
  // 실외기 (옥상에 seed 로 한두 개)
  for (int i = 0, n = 1 + v.pick(2); i < n; ++i) {
    const double x = cx + v.uniform(-hx + 0.2, hx - 0.2), y = cy + v.uniform(-hy + 0.2, hy - 0.2);
    parts.push_back(box(x, y, 0.16, 0.12, top, 0.2, v.shade({0.8, 0.82, 0.84}, 0.05), false).with({"metal_1", 0.3, 0.4}));
  }
}
}  // namespace

TowerBlock::TowerBlock(double width, double depth, double height, unsigned seed)
    : Solid(worn(make_parts(width, depth, height, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> TowerBlock::make_parts(double width, double depth, double height, unsigned seed) {
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0;
  const int kind = v.pick(4);
  std::vector<SolidPart> parts;
  if (kind == 0) {  // 곧은 상자
    add_storey(parts, 0, 0, hx, hy, 0.0, height, v, true);
  } else if (kind == 1) {  // 계단식: 아래 덩이 (60 %) 위에 안으로 들어간 덩이 (70 % 폭)
    const double low = 0.6 * height;
    add_storey(parts, 0, 0, hx, hy, 0.0, low, v, false);
    add_storey(parts, 0, 0, 0.7 * hx, 0.7 * hy, low, height - low, v, true);
  } else if (kind == 2) {  // ㄱ 자: 뒤쪽 긴 덩이 + 앞 왼쪽 덩이
    add_storey(parts, 0, hy / 2.0, hx, hy / 2.0, 0.0, height, v, true);
    add_storey(parts, -hx / 2.0, -hy / 2.0, hx / 2.0, hy / 2.0, 0.0, height * v.uniform(0.75, 1.0), v, true);
  } else {  // 왕관: 본체 (85 %) 위에 좁은 꼭대기 + 안테나
    const double base = 0.85 * height;
    add_storey(parts, 0, 0, hx, hy, 0.0, base, v, true);
    add_storey(parts, 0, 0, 0.6 * hx, 0.6 * hy, base, height - base, v, true);
    parts.push_back(cyl(0, 0, 0.012, height, 0.7 * height * 0.3, {0.6, 0.6, 0.62}, false).with({"metal_1", 0.3, 0.4}));
  }
  return parts;
}

}  // namespace srf_simulator
