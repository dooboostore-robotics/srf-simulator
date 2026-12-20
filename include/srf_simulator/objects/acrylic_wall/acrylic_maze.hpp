#pragma once
// 아크릴 미로 한 벌: 벽 중심선 (양 끝점) 들 → 아크릴 벽판 (AcrylicWall) + 기둥 (MazePillar) 과 그 충돌 상자.
//   벽은 다른 벽의 끝이 닿는 자리와 max_panel 마다 판을 나눈다 (실물 판 길이). 판 끝마다 기둥:
//   판 둘 이상이 만나면 파란 연결 기둥, 판 하나만 닿는 끝은 알루미늄 프로파일 (분리수거 미로와 같은 규칙)
#include <memory>
#include <vector>

#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator {

struct MazeSegment {
  double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
};

struct AcrylicMazeOptions {
  double wall_height = 0.30;
  double thickness = 0.012;
  double pillar_size = 0.04;
  double max_panel = 0.75;  // 이보다 긴 벽은 같은 길이 판 여럿으로 (그 사이는 연결 기둥)
  unsigned seed = 0;        // 판 · 기둥마다 이 seed 에서 뽑은 seed (얼룩 · 색 · 나사 자리가 다르다)
};

struct AcrylicMaze {
  std::vector<std::unique_ptr<Solid>> objects;  // pose 가 정해진 판 · 기둥 (World::add 하거나 visuals 만 그린다)
  std::vector<Wall> walls;                      // 같은 판 · 기둥의 충돌 · 라이다 상자 (World::add_wall)
};

AcrylicMaze build_acrylic_maze(const std::vector<MazeSegment>& segments, const AcrylicMazeOptions& options = {});

}  // namespace srf_simulator
