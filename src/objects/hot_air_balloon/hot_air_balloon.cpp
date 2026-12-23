#include "srf_simulator/objects/hot_air_balloon/hot_air_balloon.hpp"

#include <algorithm>
#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/texture_path.hpp"
#include "srf_simulator/roughness.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;

// 풍선 옆모양 (seed): 세로 반높이 / 반지름 과 위 (t = 1) 쪽으로 좁아지는 정도 (c: 가장 넓은 자리, 0 = 아래 · 1 = 위)
struct Shape {
  double height_ratio;
  double widest;
};
constexpr std::array<Shape, 4> kShapes{{{1.0, 0.5},    // 둥근 (기본 열기구)
                                        {0.8, 0.5},    // 납작
                                        {1.3, 0.42},   // 길쭉 (양파 모양)
                                        {1.0, 0.62}}};  // 물방울 (위가 좁다)

// 옆모양을 회전체로 — 아래 입구 (반지름 0.28 R, 열린 자리) 에서 위 꼭대기 (0) 까지. uv 는 둘레 0..1 · 아래 0 → 위 1 (그림이 풍선 한 바퀴)
std::shared_ptr<const Mesh> envelope_mesh(double radius, Shape shape) {
  constexpr int kSteps = 40, kSegments = 48;
  constexpr double kMouth = 0.28;
  const double half = radius * shape.height_ratio;
  std::vector<Vec2f> profile;
  for (int i = 0; i <= kSteps; ++i) {
    const double t = static_cast<double>(i) / kSteps;
    const double u = t < shape.widest ? (t - shape.widest) / shape.widest : (t - shape.widest) / (1.0 - shape.widest);
    const double g = std::max(kMouth, std::sqrt(std::max(0.0, 1.0 - u * u)));
    profile.push_back({radius * (i == kSteps ? 0.0 : g), -half + 2.0 * half * t});
  }
  auto raw = lathe(profile, kSegments);
  auto mesh = std::make_shared<Mesh>(*raw);
  // lathe 의 uv 는 m 단위 — 둘레 0..1 · 높이 0..1 로 다시 매긴다 (그림이 세로로 한 장 · 가로로 한 바퀴)
  const auto rows = static_cast<std::size_t>(profile.size());
  for (std::size_t k = 0; k < mesh->uvs.size(); ++k) {
    const std::size_t s = k / rows, i = k % rows;
    mesh->uvs[k] = {static_cast<float>(static_cast<double>(s) / kSegments), static_cast<float>(static_cast<double>(i) / (rows - 1))};
  }
  return mesh;
}
}  // namespace

HotAirBalloon::HotAirBalloon(double radius, double center_height, unsigned seed) : radius_(radius) {
  Variation v(seed);
  envelope_tint_ = v.shade({1.0, 1.0, 1.0}, 0.04);
  const Shape shape = kShapes[static_cast<std::size_t>(v.pick(static_cast<int>(kShapes.size())))];
  half_height_ = radius * shape.height_ratio;
  envelope_ = envelope_mesh(radius, shape);
  envelope_texture_ = v.material("balloon", {1, 2, 3}) + ".png";
  wicker_ = v.pick(2) == 1;
  z = center_height;
  sides = 0;  // 화면은 visuals() 로 그린다
  height = center_height + half_height_;
}

void HotAirBalloon::visuals(std::vector<RobotVisual>& out) const {
  const double cx = pose.x, cy = pose.y, cz = z;
  const srf_engine::msgs::Transform identity{{0, 0, 0}, {0, 0, 0, 1}};
  RobotVisual envelope;
  envelope.type = RobotVisualType::Mesh;
  envelope.mesh = envelope_;
  envelope.color = envelope_tint_;
  envelope.texture = texture_path(envelope_texture_);
  envelope.texture_size = 1.0;  // 메시 uv 가 이미 0..1 (그림 한 장 = 풍선 한 바퀴 · 세로 전체)
  envelope.gloss = 0.3;
  envelope.roughness = roughness::kFabric;
  envelope.transform = identity;
  envelope.transform.translation = {cx, cy, cz};
  out.push_back(envelope);

  // 바구니: 풍선 아래 0.25 m 에 매달린다 (나무 상자 32 × 32 × 22 cm · 등나무 통 지름 33 cm, 높이 20 cm)
  const double mouth = cz - half_height_ + 0.02;
  const double basket_top = cz - half_height_ - 0.25, basket_bottom = basket_top - 0.22;
  RobotVisual basket;
  basket.transform = identity;
  basket.color = {0.82, 0.62, 0.42};
  basket.texture = texture_path("wood_3");
  basket.texture_size = 0.3;
  if (wicker_) {
    basket.type = RobotVisualType::Mesh;
    basket.mesh = lathe({{0.0, 0.0}, {0.14, 0.0}, {0.165, 0.2}}, 32);
    basket.transform.translation = {cx, cy, basket_bottom};
    basket.texture = texture_path("wood_2");
  } else {
    basket.type = RobotVisualType::Box;
    basket.size = {0.32, 0.32, 0.22};
    basket.transform.translation = {cx, cy, basket_bottom + 0.11};
  }
  out.push_back(basket);

  // 줄: 바구니 네 귀퉁이 둘레에서 풍선 입구까지
  const double rope_len = mouth - basket_top, rope_mid = (basket_top + mouth) / 2.0;
  const double ring = wicker_ ? 0.15 : 0.16;
  for (int i = 0; i < 4; ++i) {  // 줄 넷 (테스트 · 화면 계약: 풍선 · 바구니 · 줄 넷)
    const double a = kPi / 4.0 + kPi / 2.0 * i;
    RobotVisual rope;
    rope.type = RobotVisualType::Cylinder;
    rope.radius = 0.004;
    rope.length = rope_len;
    rope.color = {0.35, 0.28, 0.2};
    rope.roughness = roughness::kFabric;
    rope.transform = identity;
    rope.transform.translation = {cx + ring * std::cos(a), cy + ring * std::sin(a), rope_mid};
    out.push_back(rope);
  }
}

void HotAirBalloon::move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) {
  pose = new_pose;
  z = std::max(new_z, half_height_ + 0.6);
  height = z + half_height_;
  velocity = {0.0, 0.0};
}

}  // namespace srf_simulator
