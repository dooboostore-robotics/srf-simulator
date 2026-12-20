#pragma once
#include "srf_simulator/world.hpp"

namespace srf_simulator::worlds {

// 레슨 경기장 (lessons 20 · 21 의 arena_1216_final): 4.8 × 4.4 m 아크릴 미로 (일방통행 순환로 · 주차 칸) + 카펫 바닥.
//   벽 높이 21 cm. 벽 중심선은 지도 (0.025 m / 칸, 원점 (−0.431, −0.782)) 의 벽 칸을 세로 · 가로 구간으로 잘라 얻은 것 (16 개) —
//   월드 좌표 = 지도 좌표 (출발점 H1 ~ H4 · 목적지 G1 ~ G4 를 그대로 쓴다). 벽은 아크릴 판 · 기둥 (build_acrylic_maze), 바닥은 카펫.
class ArenaWorld final : public World {
 public:
  ArenaWorld();
  static constexpr double kWallHeight = 0.21;
};

// 같은 경기장을 이미 있는 월드에 채운다 (물리 켬)
void add_arena(World& world);

}  // namespace srf_simulator::worlds
