#include "srf_simulator/objects/bookshelf/bookshelf.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include <algorithm>
#include <array>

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
  using namespace fittings;
  std::vector<SolidPart> parts;
  for (const double sy : {-1.0, 1.0}) board(parts, box(0, sy * (hy - kBoard / 2.0), sx, kBoard / 2.0, base, shelf_height - base, oak).with(wood), 0.002);
  Variation look(seed * 7919U + 5U);  // 책의 겉모습만: 자리 · 크기의 차례는 안 건드린다
  std::array<Pile, 7> covers;
  Pile pages, bands;
  if (back) parts.push_back(box(-hx + 0.005, 0, 0.005, hy, base, shelf_height - base, {0.7, 0.52, 0.35}).with(wood));
  if (plinth) parts.push_back(box(hx - 0.03, 0, 0.03, hy - 0.03, 0.0, base, {0.12, 0.12, 0.13}, true).with({"plastic_1", 0.3, 0.4}));  // 걸레받이 (앞쪽으로 들어간 검은 띠)
  const double gap = (shelf_height - kBoard) / shelves;
  const Color books[] = {{0.62, 0.12, 0.10}, {0.12, 0.28, 0.52}, {0.15, 0.42, 0.22}, {0.85, 0.72, 0.35}, {0.22, 0.20, 0.25}, {0.75, 0.35, 0.12}, {0.9, 0.88, 0.82}};
  for (int i = 0; i <= shelves; ++i) {
    const double z = base + i * gap;
    board(parts, box(0, 0, sx, hy - kBoard, z, kBoard, oak).with(wood), 0.002);
    if (i == shelves) break;
    // 책: 왼쪽 옆판부터 오른쪽으로, 두께 · 높이 · 깊이를 seed 로 조금씩 다르게. 끝에 몇 칸은 비운다
    double y = -hy + kBoard + 0.004;
    const double end = hy - kBoard - 0.06 - 0.12 * v.uniform(0.0, 1.0);
    while (y < end) {
      const double thick = 0.018 + 0.03 * v.uniform(0.0, 1.0), tall = std::min(gap - kBoard - 0.02, 0.17 + 0.13 * v.uniform(0.0, 1.0)), deep = hx * (0.7 + 0.25 * v.uniform(0.0, 1.0));
      const int tint = v.pick(7);
      parts.push_back(hidden(box(hx - deep - 0.01, y + thick / 2.0, deep / 2.0, thick / 2.0 - 0.001, z + kBoard, tall, v.shade(books[tint], 0.05), false)));
      // 표지 두 장 + 둥근 책등 + 속지. 가끔 몇 mm 들어가 꽂힌다
      const double x = hx - deep - 0.01 - (look.chance(0.4) ? look.uniform(0.0, 0.012) : 0.0), yc = y + thick / 2.0, zc = z + kBoard + tall / 2.0, half = thick / 2.0 - 0.001;
      Pile& cover = covers[static_cast<std::size_t>(tint)];
      for (const double side : {-1.0, 1.0}) cover.add(grid_box(deep / 2.0, 0.0012, tall / 2.0, 1.0), x, yc + side * (half - 0.0012), zc);
      cover.add(extrude({{deep / 2.0 - 0.004, -half}, {deep / 2.0, -0.5 * half}, {deep / 2.0, 0.5 * half}, {deep / 2.0 - 0.004, half}}, tall / 2.0), x, yc, zc, 0.0, 0.0, 1.5707963267948966);
      pages.add(grid_box(deep / 2.0 - 0.004, half - 0.0024, tall / 2.0 - 0.003, 1.0), x - 0.001, yc, zc);
      if (look.chance(0.65)) {  // 책등의 제목 띠
        const double w = 0.5 * half, at = look.uniform(0.15, 0.32) * tall;
        bands.add(grid_box(0.0004, w, look.uniform(0.012, 0.03), 1.0), x + deep / 2.0 + 0.0002, yc, zc + at);
        if (look.chance(0.5)) bands.add(grid_box(0.0004, w, 0.0025, 1.0), x + deep / 2.0 + 0.0002, yc, zc - 0.36 * tall);
      }
      y += thick;
    }
    if (vase && v.chance(0.3)) {  // 선반 한쪽 끝의 꽃병 (원기둥)
      parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.05, 0.0}, {0.06, 0.12}, {0.03, 0.2}, {0.0, 0.2}}), hx * 0.4, end - 0.05, z + kBoard, {0.6, 0.72, 0.8}).with({"plastic", 0.2, 0.5}));
    }
  }
  for (std::size_t i = 0; i < covers.size(); ++i) parts.push_back(covers[i].part(books[i], {"fabric_light", 0.15, 0.15}));
  parts.push_back(pages.part({0.93, 0.9, 0.82}, {"paper", 0.2, 0.05}));
  parts.push_back(bands.part({0.93, 0.88, 0.72}, {"paper", 0.2, 0.2}));
  return parts;
}

}  // namespace srf_simulator
