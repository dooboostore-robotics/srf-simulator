#pragma once
// 교실 11 × 17 m, 천장 2.9 m — 손에 든 실물 D435 로 걸은 방 (2026-12-22 녹화 171532 · 172113) 의 크기와 길을 옮긴 어수선한 방.
//   서쪽에 사물함과 책장, 북쪽에 창과 긴 탁자, 동쪽은 화이트보드만 붙은 17 m 벽 (옆을 걸으면 평면 하나가 이어진다), 남쪽에 스크린 · 화면 · 문, 가운데는 책상 · 의자 세 묶음 (통로 y 7.3 · 11).
//   모든 것은 objects/ 의 오브젝트다. 사람이 다니는 길 (tests/rgbd-slam/simulator/routes.hpp): 벽 안쪽 (x 1.3 · 9.9, y 1.7 · 15.9) 과 책상 사이 (y 7.3 · 11, x 8.7)
#include "srf_simulator/world.hpp"

namespace srf_simulator::worlds {

class ClassroomWorld final : public World {
 public:
  // seed: 책상 · 의자 · 소품의 자리와 모양, 사물함 수, 문의 자리 (남쪽 벽의 오른쪽 · 왼쪽) 와 열린 각, 벽마다 마감 · 굴곡
  // wall_waviness (m): 칠한 벽 면의 굴곡 크기, 0 = 평면. 창은 늘 평면이다
  explicit ClassroomWorld(unsigned seed = 1, double wall_waviness = 0.0);
};

}  // namespace srf_simulator::worlds
