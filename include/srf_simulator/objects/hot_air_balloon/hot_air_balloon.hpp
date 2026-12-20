#pragma once
#include <vector>

#include "srf_simulator/world.hpp"

namespace srf_simulator {

// 열기구 (떠 있는 장식): 풍선 (balloon.png 의 세로 띠 3색 · 흰 띠 · 짙은 입구) + 바구니 + 줄 넷. 물리 몸이 없다 — 드론이 지나가고 부딪히지 않는다.
//   pose 는 풍선 가운데 (x, y), z = 풍선 가운데 높이 (m). move_to 로 옮긴다 (화면에서 Ctrl+끌기 · Shift+끌기 = 높이).
//   화면에서 집을 수 있게 움직이는 물체다 (id 를 받는다). 3D 라이다는 이 물체를 보지 않는다 (물리 몸이 없어 광선에 안 맞는다)
class HotAirBalloon final : public WorldObject {
 public:
  explicit HotAirBalloon(double radius = 0.7, double center_height = 3.55, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "hot_air_balloon"; }
  void visuals(std::vector<RobotVisual>& out) const override;
  // 풍선 가운데 높이는 풍선 반지름 + 0.6 m 밑으로 내려가지 않는다 (바구니가 땅에 닿지 않게)
  void move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) override;

  [[nodiscard]] double radius() const { return radius_; }

 private:
  double radius_;
  std::array<double, 3> envelope_tint_;  // 풍선 색 조정 (seed 로 조금)
};

}  // namespace srf_simulator
