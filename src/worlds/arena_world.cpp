#include "srf_simulator/worlds/arena_world.hpp"

#include <vector>

#include "srf_simulator/objects/acrylic_wall/acrylic_maze.hpp"
#include "srf_simulator/objects/carpet_floor/carpet_floor.hpp"

namespace srf_simulator::worlds {

namespace {
// 벽 중심선 (x0 y0 x1 y1, m) — 지도에서 뽑은 것 (레슨 arena_map 의 wall_boxes 와 같은 벽)
const std::vector<MazeSegment> kWalls = {
    {-0.156, -0.357, 4.294, -0.357},
    {3.544, 1.493, 4.294, 1.493},
    {1.369, 1.543, 2.769, 1.543},
    {-0.156, 1.568, 0.594, 1.568},
    {-0.156, 3.418, 4.294, 3.418},
    {-0.156, -0.357, -0.156, 3.418},
    {0.594, 1.118, 0.594, 1.568},
    {0.669, 2.968, 0.669, 3.418},
    {1.269, -0.357, 1.269, 0.093},
    {1.369, 1.543, 1.369, 1.993},
    {2.069, 0.318, 2.069, 2.718},
    {2.769, 1.093, 2.769, 1.543},
    {2.869, 2.968, 2.869, 3.418},
    {3.469, -0.357, 3.469, 0.093},
    {3.544, 1.493, 3.544, 1.943},
    {4.294, -0.357, 4.294, 3.418},
};
}  // namespace

ArenaWorld::ArenaWorld() { add_arena(*this); }

void add_arena(World& world) {
  world.enable_physics();
  // 카펫 바닥: 지도 범위 (−0.731 ~ 4.694, −1.082 ~ 3.918) 를 덮는다
  world.add(std::make_unique<CarpetFloor>(5.425, 5.0, 0, 0), srf_engine::msgs::Pose2D{1.9815, 1.418, 0.0});
  // 벽: 아크릴 판 · 기둥 (분리수거 미로와 같은 것) — 판마다 충돌 · 광선 몸이 있다
  AcrylicMazeOptions options;
  options.wall_height = ArenaWorld::kWallHeight;
  for (auto& object : build_acrylic_maze(kWalls, options).objects) {
    const auto at = object->pose;
    world.add(std::move(object), at);
  }
}

}  // namespace srf_simulator::worlds
