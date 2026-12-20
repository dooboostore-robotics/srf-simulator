#include "srf_simulator/objects/hot_air_balloon/hot_air_balloon.hpp"

#include <algorithm>

#include "srf_simulator/objects/solid/texture_path.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

HotAirBalloon::HotAirBalloon(double radius, double center_height, unsigned seed) : radius_(radius) {
  Variation v(seed);
  envelope_tint_ = v.shade({1.0, 1.0, 1.0}, 0.04);
  z = center_height;
  sides = 0;  // 화면은 visuals() 로 그린다
  height = center_height + radius;
}

void HotAirBalloon::visuals(std::vector<RobotVisual>& out) const {
  const double r = radius_, cx = pose.x, cy = pose.y, cz = z;
  const srf_engine::msgs::Transform identity{{0, 0, 0}, {0, 0, 0, 1}};
  RobotVisual envelope;
  envelope.type = RobotVisualType::Sphere;
  envelope.radius = r;
  envelope.color = envelope_tint_;
  envelope.texture = texture_path("balloon.png");
  envelope.texture_size = 2.0 * kPi * r;  // 그림 한 바퀴 = 둘레
  envelope.gloss = 0.3;
  envelope.transform = identity;
  envelope.transform.translation = {cx, cy, cz};
  out.push_back(envelope);

  // 바구니: 풍선 아래 0.25 m 에 매달린 나무 상자 (32 × 32 × 22 cm)
  const double basket_top = cz - r - 0.25, basket_mid = basket_top - 0.11;
  RobotVisual basket;
  basket.type = RobotVisualType::Box;
  basket.size = {0.32, 0.32, 0.22};
  basket.color = {0.82, 0.62, 0.42};
  basket.texture = texture_path("wood_3");
  basket.texture_size = 0.3;
  basket.transform = identity;
  basket.transform.translation = {cx, cy, basket_mid};
  out.push_back(basket);

  // 줄 넷 (바구니 네 귀퉁이에서 풍선 입구까지)
  const double mouth = cz - r + 0.02, rope_mid = (basket_top + mouth) / 2.0, rope_len = mouth - basket_top;
  for (const double sx : {-1.0, 1.0}) {
    for (const double sy : {-1.0, 1.0}) {
      RobotVisual rope;
      rope.type = RobotVisualType::Cylinder;
      rope.radius = 0.004;
      rope.length = rope_len;
      rope.color = {0.35, 0.28, 0.2};
      rope.transform = identity;
      rope.transform.translation = {cx + sx * 0.15, cy + sy * 0.15, rope_mid};
      out.push_back(rope);
    }
  }
}

void HotAirBalloon::move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) {
  pose = new_pose;
  z = std::max(new_z, radius_ + 0.6);
  height = z + radius_;
  velocity = {0.0, 0.0};
}

}  // namespace srf_simulator
