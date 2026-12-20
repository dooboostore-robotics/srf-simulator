#include "srf_simulator/objects/bookshelf/bookshelf.hpp"

#include "srf_simulator/objects/solid/wear.hpp"
#include <algorithm>

namespace srf_simulator {

Bookshelf::Bookshelf(double width, double depth, double shelf_height, unsigned seed) : Solid(worn(make_parts(width, depth, shelf_height), seed, Wear::furniture()), 40.0) {}

std::vector<SolidPart> Bookshelf::make_parts(double width, double depth, double shelf_height) {
  constexpr double kBoard = 0.02;
  const Color oak{0.82, 0.62, 0.42};
  const Surface wood{"wood", 0.8, 0.3};
  const double hx = width / 2.0, hy = depth / 2.0;
  std::vector<SolidPart> parts{box(0, -hy + kBoard / 2.0, hx, kBoard / 2.0, 0.0, shelf_height, oak).with(wood),
                               box(0, hy - kBoard / 2.0, hx, kBoard / 2.0, 0.0, shelf_height, oak).with(wood),
                               box(-hx + 0.005, 0, 0.005, hy, 0.0, shelf_height, {0.7, 0.52, 0.35}).with(wood)};
  constexpr int kShelves = 5;
  const double gap = (shelf_height - kBoard) / kShelves;
  const Color books[] = {{0.62, 0.12, 0.10}, {0.12, 0.28, 0.52}, {0.15, 0.42, 0.22}, {0.85, 0.72, 0.35}, {0.22, 0.20, 0.25}, {0.75, 0.35, 0.12}, {0.9, 0.88, 0.82}};
  unsigned seed = 7;
  const auto next = [&seed]() { seed = seed * 1103515245U + 12345U; return static_cast<double>((seed >> 16) & 0x7fff) / 32767.0; };
  for (int i = 0; i <= kShelves; ++i) {
    const double z = i * gap;
    parts.push_back(box(0, 0, hx, hy - kBoard, z, kBoard, oak).with(wood));
    if (i == kShelves) break;
    // 책: 왼쪽 옆판부터 오른쪽으로, 두께 · 높이 · 깊이를 조금씩 다르게. 끝에 몇 칸은 비운다
    double y = -hy + kBoard + 0.004;
    const double end = hy - kBoard - 0.06 - 0.12 * next();
    while (y < end) {
      const double thick = 0.018 + 0.03 * next(), tall = std::min(gap - kBoard - 0.02, 0.17 + 0.13 * next()), deep = hx * (0.7 + 0.25 * next());
      parts.push_back(box(hx - deep - 0.01 + deep / 2.0 * 0, y + thick / 2.0, deep / 2.0, thick / 2.0 - 0.001, z + kBoard, tall,
                          books[static_cast<std::size_t>(next() * 6.99)], false).with({"plastic_1", 0.3, 0.25}));
      y += thick;
    }
  }
  return parts;
}

}  // namespace srf_simulator
