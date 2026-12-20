#pragma once
#include "srf_simulator/world.hpp"

namespace srf_simulator::worlds {

// 벽돌 방 5 × 4 m (x −1 ~ 4, y −1.5 ~ 2.5): 벽돌 벽 (높이 50 cm), 포스터 칠벽 칸막이 · 나무 살 칸막이, 책장 · 나무 상자 둘 · 줄무늬 기둥 · 드럼통 · 낮은 의자,
//   풀 언덕 (12 cm) · 경사로 (10 cm), 서쪽 마루 · 동쪽 타일 · 러그 한 장. 바닥은 ±2 cm 로 물결친다 (화면만 — 바퀴는 평평한 바닥을 달린다).
//   언덕 · 경사로 · 벽 · 가구는 부딪힌다 (바퀴로는 못 넘는다). 의자 · 러그 · 바닥 그림은 부딪히지 않는다.
class BrickRoomWorld final : public World {
 public:
  BrickRoomWorld();
};

// 같은 방을 이미 있는 월드에 채운다 (물리 켬)
void add_brick_room(World& world);

}  // namespace srf_simulator::worlds
