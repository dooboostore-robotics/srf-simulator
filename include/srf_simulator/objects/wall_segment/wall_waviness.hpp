#pragma once
// 벽 면의 굴곡: 미장 · 석고보드 벽은 자로 잰 평면이 아니다 — 긴 파장 (1 ~ 4 m) 의 휨에 짧은 파장 (0.4 ~ 1 m) 의 작은 요철이 얹힌다 (seed 로 정해진다, 앞뒤 면이 서로 다르다).
//   크기 (amplitude): 면이 기준 평면에서 벗어나는 최대 (m). 벽 양 끝 kEdge 안에서 0 으로 줄어 이웃 벽 · 문틀과 이음새가 벌어지지 않는다.
//   벽 좌표: x = 길이 방향 (가운데 0), y = 두께 방향, z = 바닥에서 높이 (WallSegment 와 같다)
#include <array>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

class WallWaviness {
 public:
  // DIN 18202 표 3 "마감된 벽 (미장 벽 · 벽 마감재)": 곧은 자를 대고 잰 틈 (Stichmaß) 한계 0.1 m 에 3 · 1 m 에 5 · 4 m 에 10 · 10 m 에 20 · 15 m 에 25 mm
  //   (https://bauforumstahl.de/wp-content/uploads/2024/06/B.11.1.1.1_Arbeitshilfe_Allgemeines_Hochbautoleranzen.pdf).
  //   ±5 mm 면 어느 두 점에 자를 대도 틈이 10 mm 를 못 넘는다 = 4 m 한계. 짧은 거리의 한계는 시험 (test_wall_waviness.cpp) 이 잰다
  static constexpr double kFinishedWall = 0.005;
  static constexpr double kEdge = 0.3;  // 양 끝에서 굴곡이 줄어드는 거리 (m)
  static constexpr double kCell = 0.1;  // 메시 격자 (m)

  WallWaviness(double length, double thickness, double amplitude, unsigned seed);

  // 면이 바깥으로 나온 거리 (m, 음수 = 들어갔다). front = +y 면
  [[nodiscard]] double outward(bool front, double x, double z) const;
  // 벽 좌표의 (x, y, z) 에 yaw 로 놓인 메시를 벽 면을 따라 휜 사본 (벽 좌표): 면에 붙은 것 (걸레받이 · 띠 · 얼룩) 이 면과 같이 움직인다
  [[nodiscard]] std::shared_ptr<const Mesh> bend(const Mesh& mesh, double x, double y, double z, double yaw = 0.0) const;
  // 벽 몸 (바닥 0 ~ height, 닫힌 메시)
  [[nodiscard]] std::shared_ptr<const Mesh> body(double height) const { return bend(*grid_box(half_length_, half_thickness_, height / 2.0, kCell), 0.0, 0.0, height / 2.0); }

 private:
  struct Wave {
    double kx, kz, phase, amplitude;
  };
  double half_length_, half_thickness_;
  std::array<std::array<Wave, 6>, 2> waves_;  // 뒤 (−y) · 앞 (+y) 면
};

}  // namespace srf_simulator
