#pragma once
// 사무실 월드 30 × 18 m (x -1 ~ 29, y -1 ~ 17). MazeWorld · RoomWorld 처럼 World 를 상속해 생성자에서 장면을 채운다.
//   tests/rgbd-slam/simulator/world/scene.hpp 의 make_office 와 같은 배치: 가운데 복도 (y 7 ~ 9) · 남쪽 열린 사무 공간과 회의실 둘 · 북쪽 방 넷.
//   모든 것은 objects/ 의 오브젝트 (WorldObject) 다 — 물리 (MuJoCo) 를 켜고 놓는다. 문은 폭 1.1 m 로 벽을 비운 자리이고, 그중 일부에 여닫이 문 (Door) 이 열린 채 달린다.
//   seed: 벽 조각마다 마감 · 얼룩 · 굴곡, 벽 한 줄마다 아주 작은 자리 · 각도 어긋남 (DIN 18202 직각도 한계 안), 어느 문 자리에 문이 달리고 얼마나 열렸나. 가구 배치는 늘 같다
//   wall_waviness (m): 벽 면의 굴곡 크기 (objects/wall_segment/wall_waviness.hpp). 0 = 평면
#include "srf_simulator/world.hpp"

namespace srf_simulator::worlds {

class OfficeWorld final : public World {
 public:
  explicit OfficeWorld(unsigned seed = 0, double wall_waviness = 0.0);
};

}  // namespace srf_simulator::worlds
