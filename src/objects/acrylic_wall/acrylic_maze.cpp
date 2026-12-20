#include "srf_simulator/objects/acrylic_wall/acrylic_maze.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

#include "srf_engine/util/random.hpp"

#include "srf_simulator/objects/acrylic_wall/acrylic_wall.hpp"
#include "srf_simulator/objects/maze_pillar/maze_pillar.hpp"

namespace srf_simulator {

AcrylicMaze build_acrylic_maze(const std::vector<MazeSegment>& segments, const AcrylicMazeOptions& options) {
  constexpr double kTol = 1e-4;
  const auto key = [](double x, double y) { return std::make_pair(std::lround(x * 1e4), std::lround(y * 1e4)); };
  std::map<std::pair<long, long>, std::pair<double, double>> nodes;  // 판 끝 → 자리
  std::map<std::pair<long, long>, int> degree;                       // 판 끝에 닿는 판 수
  AcrylicMaze maze;
  srf_engine::Random random(options.seed);
  for (const auto& s : segments) {
    const double dx = s.x1 - s.x0, dy = s.y1 - s.y0, length = std::hypot(dx, dy);
    if (length < kTol) continue;
    // 나누는 자리 (0 ~ 1): 양 끝 + 다른 벽의 끝이 이 벽 위에 닿는 곳
    std::vector<double> cuts{0.0, 1.0};
    for (const auto& o : segments) {
      for (const auto& [px, py] : {std::pair{o.x0, o.y0}, std::pair{o.x1, o.y1}}) {
        const double t = ((px - s.x0) * dx + (py - s.y0) * dy) / (length * length);
        const double off = std::abs((px - s.x0) * dy - (py - s.y0) * dx) / length;
        if (t > kTol && t < 1.0 - kTol && off < kTol) cuts.push_back(t);
      }
    }
    std::sort(cuts.begin(), cuts.end());
    for (std::size_t i = 0; i + 1 < cuts.size(); ++i) {
      const double span = (cuts[i + 1] - cuts[i]) * length;
      if (span < kTol) continue;
      const int n = std::max(1, static_cast<int>(std::ceil(span / options.max_panel - 1e-9)));
      for (int k = 0; k < n; ++k) {
        const double t0 = cuts[i] + (cuts[i + 1] - cuts[i]) * k / n, t1 = cuts[i] + (cuts[i + 1] - cuts[i]) * (k + 1) / n;
        const double ax = s.x0 + dx * t0, ay = s.y0 + dy * t0, bx = s.x0 + dx * t1, by = s.y0 + dy * t1;
        const double yaw = std::atan2(dy, dx), panel = span / n;
        auto wall = std::make_unique<AcrylicWall>(panel, options.wall_height, options.thickness, random.next_seed());
        wall->pose = {(ax + bx) / 2.0, (ay + by) / 2.0, yaw};
        maze.walls.push_back({(ax + bx) / 2.0, (ay + by) / 2.0, panel / 2.0, options.thickness / 2.0, options.wall_height, true, yaw});
        maze.objects.push_back(std::move(wall));
        for (const auto& [px, py] : {std::pair{ax, ay}, std::pair{bx, by}}) {
          nodes[key(px, py)] = {px, py};
          ++degree[key(px, py)];
        }
      }
    }
  }
  const double pillar_height = options.wall_height + 0.005;
  for (const auto& [k, at] : nodes) {
    const auto kind = degree[k] >= 2 ? MazePillar::Kind::Connector : MazePillar::Kind::Profile;
    auto pillar = std::make_unique<MazePillar>(kind, options.pillar_size, pillar_height, random.next_seed());
    pillar->pose = {at.first, at.second, 0.0};
    maze.walls.push_back({at.first, at.second, options.pillar_size / 2.0, options.pillar_size / 2.0, pillar_height, true, 0.0});
    maze.objects.push_back(std::move(pillar));
  }
  return maze;
}

}  // namespace srf_simulator
