#include "collision_fit.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace srf_simulator::usd_import {
namespace {
using Cell = std::array<int, 3>;

struct Grid {
  std::array<double, 3> low{}, size{}, step{};
  Cell n{};
  std::vector<std::uint8_t> full;
  std::size_t at(const Cell& c) const { return (static_cast<std::size_t>(c[2]) * static_cast<std::size_t>(n[1]) + static_cast<std::size_t>(c[1])) * static_cast<std::size_t>(n[0]) + static_cast<std::size_t>(c[0]); }
  template <class F>
  void each(F&& f) const {
    for (int z = 0; z < n[2]; ++z) for (int y = 0; y < n[1]; ++y) for (int x = 0; x < n[0]; ++x) f(Cell{x, y, z});
  }
};

Grid fill(const std::vector<std::array<double, 3>>& corners, int cells) {
  Grid grid;
  std::array<double, 3> high = grid.low = corners.front();
  for (const auto& p : corners) for (std::size_t k = 0; k < 3; ++k) grid.low[k] = std::min(grid.low[k], p[k]), high[k] = std::max(high[k], p[k]);
  for (std::size_t k = 0; k < 3; ++k) if ((grid.size[k] = high[k] - grid.low[k]) < 1e-3) grid.low[k] -= (1e-3 - grid.size[k]) / 2, grid.size[k] = 1e-3;  // 종이처럼 얇은 것
  const double cell = std::max({grid.size[0], grid.size[1], grid.size[2]}) / cells;
  for (std::size_t k = 0; k < 3; ++k) grid.n[k] = std::max(1, static_cast<int>(std::lround(grid.size[k] / cell))), grid.step[k] = grid.size[k] / grid.n[k];
  const double fine = std::min({grid.step[0], grid.step[1], grid.step[2]}) / 2;
  grid.full.assign(static_cast<std::size_t>(grid.n[0]) * static_cast<std::size_t>(grid.n[1]) * static_cast<std::size_t>(grid.n[2]), 0);
  for (std::size_t i = 0; i + 2 < corners.size(); i += 3) {
    const auto &a = corners[i], &b = corners[i + 1], &c = corners[i + 2];
    double longest = 0.0;
    for (const auto& [p, q] : {std::pair{a, b}, std::pair{b, c}, std::pair{c, a}}) longest = std::max(longest, std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]));
    const int steps = std::max(1, static_cast<int>(std::ceil(longest / fine)));
    for (int u = 0; u <= steps; ++u) for (int v = 0; u + v <= steps; ++v) {
      Cell cell_at{};
      for (std::size_t k = 0; k < 3; ++k) {
        const double p = a[k] + (b[k] - a[k]) * u / steps + (c[k] - a[k]) * v / steps;
        cell_at[k] = std::clamp(static_cast<int>((p - grid.low[k]) / grid.step[k]), 0, grid.n[k] - 1);
      }
      grid.full[grid.at(cell_at)] = 1;
    }
  }
  // 밖에서 붓는다: 2 = 물
  std::vector<Cell> wet;
  const auto pour = [&](const Cell& c) {
    for (std::size_t k = 0; k < 3; ++k) if (c[k] < 0 || c[k] >= grid.n[k]) return;
    if (auto& one = grid.full[grid.at(c)]; one == 0) one = 2, wet.push_back(c);
  };
  grid.each([&](const Cell& c) {
    for (std::size_t k = 0; k < 3; ++k) if (c[k] == 0 || c[k] == grid.n[k] - 1) return pour(c);
  });
  while (!wet.empty()) {
    const Cell c = wet.back();
    wet.pop_back();
    for (std::size_t k = 0; k < 3; ++k) for (const int d : {-1, 1}) {
      Cell next = c;
      next[k] += d;
      pour(next);
    }
  }
  for (auto& one : grid.full) one = one != 2;
  return grid;
}

Fit box_of(const Grid& grid, const Cell& from, const Cell& to) {  // to 는 안 든다
  Fit fit;
  for (std::size_t k = 0; k < 3; ++k) fit.size[k] = (to[k] - from[k]) * grid.step[k], fit.center[k] = grid.low[k] + (from[k] + to[k]) * grid.step[k] / 2;
  return fit;
}
}  // namespace

Solid fit_collision(const std::vector<std::array<double, 3>>& corners) {
  Solid out;
  if (corners.size() < 3) return out;
  const Grid grid = fill(corners, 40);
  const Cell whole = grid.n;
  const auto total = static_cast<double>(grid.full.size());
  const auto count = static_cast<double>(std::count(grid.full.begin(), grid.full.end(), 1));
  out.volume = count / total * grid.size[0] * grid.size[1] * grid.size[2];
  Fit fit = box_of(grid, {0, 0, 0}, whole);
  if (count >= 0.94 * total) return out.shapes = {fit}, out;
  // 둥근 것: 그 모양과 어긋난 칸이 적은가. axis 3 = 공
  const auto wrong = [&](std::size_t axis) {
    double differ = 0.0, ideal = 0.0;
    grid.each([&](const Cell& c) {
      double r = 0.0;
      for (std::size_t k = 0; k < 3; ++k) if (k != axis) r += std::pow((c[k] + 0.5) / grid.n[k] * 2 - 1, 2);
      const bool in = r <= 1.0;
      ideal += in, differ += in != (grid.full[grid.at(c)] != 0);
    });
    return differ / std::max(1.0, ideal);
  };
  const auto same = [&](std::size_t a, std::size_t b) { return std::abs(grid.size[a] - grid.size[b]) < 0.05 * std::max(grid.size[a], grid.size[b]); };
  if (same(0, 1) && same(1, 2) && wrong(3) < 0.15) return fit.kind = Fit::Kind::Sphere, out.shapes = {fit}, out;
  for (const std::size_t axis : {2, 0, 1}) {
    if (!same((axis + 1) % 3, (axis + 2) % 3) || wrong(axis) >= 0.15) continue;
    fit.kind = Fit::Kind::Cylinder, fit.axis = static_cast<int>(axis);
    return out.shapes = {fit}, out;
  }
  // 상자 여럿: 남은 데서 가장 큰 상자를 되풀이해 떼어 낸다
  // ponytail: 비스듬한 면은 계단이 된다. 더 매끄러워야 하면 볼록 조각 (convex decomposition) + 물리의 mesh 충돌
  Grid left = fill(corners, 24);
  auto rest = static_cast<double>(std::count(left.full.begin(), left.full.end(), 1));
  const double enough = 0.02 * rest;
  const auto filled = [&](const Cell& from, const Cell& to) {
    for (int z = from[2]; z < to[2]; ++z) for (int y = from[1]; y < to[1]; ++y) for (int x = from[0]; x < to[0]; ++x) if (left.full[left.at({x, y, z})] == 0) return false;
    return true;
  };
  while (rest > enough && out.shapes.size() < 64) {
    int most = 0;
    Cell from{}, to{};
    left.each([&](const Cell& c) {
      if (left.full[left.at(c)] == 0) return;
      for (const auto& order : {std::array<std::size_t, 3>{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}) {
        Cell end{c[0] + 1, c[1] + 1, c[2] + 1};
        for (const std::size_t k : order) {
          while (end[k] < left.n[k]) {
            Cell slab_from = c, slab_to = end;
            slab_from[k] = end[k], slab_to[k] = end[k] + 1;
            if (!filled(slab_from, slab_to)) break;
            ++end[k];
          }
        }
        if (const int size = (end[0] - c[0]) * (end[1] - c[1]) * (end[2] - c[2]); size > most) most = size, from = c, to = end;
      }
    });
    for (int z = from[2]; z < to[2]; ++z) for (int y = from[1]; y < to[1]; ++y) for (int x = from[0]; x < to[0]; ++x) left.full[left.at({x, y, z})] = 0;
    rest -= most;
    out.shapes.push_back(box_of(left, from, to));
  }
  return out;
}

}  // namespace srf_simulator::usd_import
