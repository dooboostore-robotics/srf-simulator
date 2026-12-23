// 건물 오브젝트 시험: seed 마다 구조가 다른지 · 문이 개구부에 맞는지 · 여닫이 문이 쉬는 각을 물리에서 지키는지.
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "srf_engine/math.hpp"
#include "srf_simulator/objects/door/door.hpp"
#include "srf_simulator/objects/wall_segment/wall_segment.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"
#include "variation.hpp"

namespace {

using srf_simulator::Door;

// 문 자리 (원점) 에서 본 모든 그림 조각의 x · y 범위 (문짝이 열려 있으면 바깥으로 뻗는다)
struct Extent {
  double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
};
Extent extent_of(const Door& door) {
  std::vector<srf_simulator::RobotVisual> visuals;
  door.visuals(visuals);
  Extent e;
  for (const auto& v : visuals) {
    if (v.decal) continue;
    const auto add = [&](double x, double y, double z) {
      const auto p = srf_engine::math::apply(v.transform, srf_engine::msgs::Vector3{x, y, z});
      e.x0 = std::min(e.x0, p.x), e.x1 = std::max(e.x1, p.x), e.y0 = std::min(e.y0, p.y), e.y1 = std::max(e.y1, p.y);
    };
    if (v.mesh)
      for (const auto& p : v.mesh->positions) add(p[0], p[1], p[2]);
    else  // 문의 나머지 조각은 상자뿐이다
      for (const double sx : {-0.5, 0.5})
        for (const double sy : {-0.5, 0.5}) add(sx * v.size[0], sy * v.size[1], 0.0);
  }
  return e;
}

}  // namespace

SRF_TEST(door_looks_differ_by_seed) {
  const auto make = [](unsigned seed) -> std::unique_ptr<srf_simulator::WorldObject> { return std::make_unique<Door>(0.95, 2.1, 0.12, seed); };
  CHECK(variation::distinct_looks(make, 8) >= 5);
}

SRF_TEST(door_closed_fits_opening_and_open_swings_out) {
  const double width = 0.95, wall = 0.12;
  int swing = 0, closed = 0, open = 0;
  for (unsigned seed = 0; seed < 16; ++seed) {
    Door door(width, 2.1, wall, seed);
    if (door.style() == Door::Style::Sliding) continue;
    ++swing;
    const Extent e = extent_of(door);
    if (door.opening() < 1e-6) {  // 닫힌 문: 개구부 안 (문틀 바깥 테두리까지)
      ++closed;
      CHECK(e.x0 >= -width / 2.0 - 0.07 && e.x1 <= width / 2.0 + 0.07);
      CHECK(e.y0 >= -wall / 2.0 - 0.03 && e.y1 <= wall / 2.0 + 0.03);
    } else if (door.opening() > 0.3) {  // 열린 문: 문짝 길이 × sin (열린 각) 만큼 한쪽 (+y) 으로 벽 밖에 나온다 (손잡이 · 두께 여유 8 cm). 쌍여닫이는 문짝이 반 폭이다
      ++open;
      const double leaf = (door.style() == Door::Style::Double ? width / 2.0 : width) - 0.04, out = leaf * std::sin(door.opening());
      CHECK(out > wall / 2.0);
      CHECK(e.y1 > out && e.y1 < out + 0.08);
      CHECK(e.y0 >= -wall / 2.0 - 0.03);
    }
  }
  CHECK(swing > 0);
}

SRF_TEST(door_held_at_rest_angle_by_physics) {
  srf_simulator::World world;
  world.enable_physics();
  for (unsigned seed = 0; seed < 16; ++seed) {
    auto door = std::make_unique<Door>(0.95, 2.1, 0.12, seed);
    if (door->style() == Door::Style::Sliding) continue;
    const double rest = door->opening();
    Door* raw = door.get();
    world.add(std::move(door), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0});
    for (int i = 0; i < 300; ++i) world.step(0.01);  // 3 s: 물리 몸이 붙고 스프링이 쉬는 각에 선다
    CHECK_NEAR(raw->opening(), rest, 0.05);
    break;  // 한 종류면 충분 (세계 한 개에 문 한 개)
  }
}

// 열린 문의 물리 몸 (광선 · 충돌) 도 그림처럼 열려 있다: 개구부 가운데로 광선이 지나가고, 닫힌 문은 막는다
SRF_TEST(door_body_is_open_where_it_is_drawn_open) {
  for (const auto style : {Door::Style::SwingLeft, Door::Style::SwingRight}) {
    for (const double angle : {0.0, 1.4}) {
      srf_simulator::World world;
      world.enable_physics();
      world.add(std::make_unique<Door>(0.95, 2.1, 0.12, 0U, style, angle), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0});
      world.step(0.01);
      CHECK(std::isinf(world.ray_distance(0.0, -1.0, M_PI / 2.0, 1.0)) == (angle > 1.0));
      const double hinge_side = style == Door::Style::SwingLeft ? -0.3 : 0.3;  // 열린 문짝은 +y 로 0.3 m 나온 자리에서 경첩 쪽에 있다
      CHECK(std::isinf(world.ray_distance(0.0, 0.5, hinge_side < 0.0 ? M_PI : 0.0, 1.0)) == (angle < 1.0));
    }
  }
}

SRF_TEST(wall_segment_finish_differs_by_seed) {
  const auto make = [](unsigned seed) -> std::unique_ptr<srf_simulator::WorldObject> {
    return std::make_unique<srf_simulator::WallSegment>(3.0, 0.12, 2.6, std::array<double, 3>{0.85, 0.84, 0.8}, seed);
  };
  CHECK(variation::distinct_looks(make, 8) >= 5);
}
