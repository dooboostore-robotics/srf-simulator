#pragma once
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "srf_simulator/world.hpp"

namespace srf_simulator {

// 열기구 (떠 있는 장식): 풍선 (옆모양 4 가지 · 그림 balloon_<n> 3 가지 — seed 로 고른다) + 바구니 (나무 상자 · 등나무 통) + 줄 넷.
//   물리 몸이 없다 — 드론이 지나가고 부딪히지 않는다. pose 는 풍선 가운데 (x, y), z = 풍선 가운데 높이 (m). move_to 로 옮긴다 (화면에서 Ctrl+끌기 · Shift+끌기 = 높이).
//   화면에서 집을 수 있게 움직이는 물체다 (id 를 받는다). 3D 라이다는 이 물체를 보지 않는다 (물리 몸이 없어 광선에 안 맞는다)
//   radius = 풍선의 가장 넓은 반지름 (발자국 기준), 세로 반높이는 옆모양마다 (둥근 1.0 · 납작 0.8 · 길쭉 1.3 · 물방울 1.0 배)
class HotAirBalloon final : public WorldObject {
 public:
  explicit HotAirBalloon(double radius = 0.7, double center_height = 3.55, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "hot_air_balloon"; }
  void visuals(std::vector<RobotVisual>& out) const override;
  // 풍선 가운데 높이는 세로 반높이 + 0.6 m 밑으로 내려가지 않는다 (바구니가 땅에 닿지 않게)
  void move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) override;
  [[nodiscard]] double radius() const { return radius_; }

 private:
  double radius_;
  double half_height_;                    // 풍선 세로 반높이 (옆모양마다 다르다)
  std::shared_ptr<const Mesh> envelope_;  // 풍선 겉모양 (지역 좌표, 가운데 원점, uv 0..1 = 그림 한 장이 풍선 한 바퀴 · 아래 → 위)
  std::string envelope_texture_;          // 풍선 그림 (balloon_<n>.png)
  std::array<double, 3> envelope_tint_;   // 풍선 색 조정 (seed 로 조금)
  bool wicker_ = false;                   // 바구니: 등나무 통 (true) 또는 나무 상자
};

}  // namespace srf_simulator
