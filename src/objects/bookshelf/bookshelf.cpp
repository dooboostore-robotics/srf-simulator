#include "srf_simulator/objects/bookshelf/bookshelf.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include <algorithm>

namespace srf_simulator {

Bookshelf::Bookshelf(double width, double depth, double shelf_height, unsigned seed) : Solid(worn(make_parts(width, depth, shelf_height, seed), seed, Wear::furniture()), 40.0) {}

// seed 마다 고르는 구조: 선반 3 ~ 5 칸 · 뒤판 있음 / 없음 (열린 뒤) · 받침 (걸레받이 · 평평) · 선반 위 꽃병 · 책 (크기 · 색 · 자리)
std::vector<SolidPart> Bookshelf::make_parts(double width, double depth, double shelf_height, unsigned seed) {
  Variation v(seed);
  constexpr double kBoard = 0.02;
  const Color oak = v.shade({0.82, 0.62, 0.42}, 0.04);
  const Surface wood{v.material("wood", {1, 2, 3, 4}), 0.8, 0.3};
  const double hx = width / 2.0, hy = depth / 2.0;
  // 선반 수 · 뒤판 · 받침 조합을 seed % 12 로 돌려 8 seed 가 모두 다른 실루엣이 되게 한다
  const int combo = static_cast<int>(seed % 12);
  const int shelves = 3 + combo % 3;
  const bool back = (combo / 3) % 2 == 0, plinth = (combo / 6) % 2 == 1, vase = v.chance(0.4);
  const double base = plinth ? 0.05 : 0.0;
  const double sx = hx - 0.004;  // 판 가장자리 (사용감 이 빠진 자리가 바깥으로 1 mm 나오는 것까지 발자국 안에)
  std::vector<SolidPart> parts{box(0, -hy + kBoard / 2.0, sx, kBoard / 2.0, base, shelf_height - base, oak).with(wood),
                               box(0, hy - kBoard / 2.0, sx, kBoard / 2.0, base, shelf_height - base, oak).with(wood)};
  if (back) parts.push_back(box(-hx + 0.005, 0, 0.005, hy, base, shelf_height - base, {0.7, 0.52, 0.35}).with(wood));
  if (plinth) parts.push_back(box(hx - 0.03, 0, 0.03, hy - 0.03, 0.0, base, {0.12, 0.12, 0.13}, true).with({"plastic_1", 0.3, 0.4}));  // 걸레받이 (앞쪽으로 들어간 검은 띠)
  const double gap = (shelf_height - kBoard) / shelves;
  const Color books[] = {{0.62, 0.12, 0.10}, {0.12, 0.28, 0.52}, {0.15, 0.42, 0.22}, {0.85, 0.72, 0.35}, {0.22, 0.20, 0.25}, {0.75, 0.35, 0.12}, {0.9, 0.88, 0.82}};
  for (int i = 0; i <= shelves; ++i) {
    const double z = base + i * gap;
    parts.push_back(box(0, 0, sx, hy - kBoard, z, kBoard, oak).with(wood));
    if (i == shelves) break;
    // 책: 왼쪽 옆판부터 오른쪽으로, 두께 · 높이 · 깊이를 seed 로 조금씩 다르게. 끝에 몇 칸은 비운다
    double y = -hy + kBoard + 0.004;
    const double end = hy - kBoard - 0.06 - 0.12 * v.uniform(0.0, 1.0);
    while (y < end) {
      const double thick = 0.018 + 0.03 * v.uniform(0.0, 1.0), tall = std::min(gap - kBoard - 0.02, 0.17 + 0.13 * v.uniform(0.0, 1.0)), deep = hx * (0.7 + 0.25 * v.uniform(0.0, 1.0));
      parts.push_back(box(hx - deep - 0.01, y + thick / 2.0, deep / 2.0, thick / 2.0 - 0.001, z + kBoard, tall,
                          v.shade(books[v.pick(7)], 0.05), false).with({"plastic_1", 0.3, 0.25}));
      y += thick;
    }
    if (vase && v.chance(0.3)) {  // 선반 한쪽 끝의 꽃병 (원기둥)
      parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.05, 0.0}, {0.06, 0.12}, {0.03, 0.2}, {0.0, 0.2}}), hx * 0.4, end - 0.05, z + kBoard, {0.6, 0.72, 0.8}).with({"plastic", 0.2, 0.5}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
