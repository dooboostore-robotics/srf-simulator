// 건물 오브젝트 시험: seed 마다 구조가 다른지 · 문이 개구부에 맞는지 · 여닫이 문이 쉬는 각을 물리에서 지키는지.
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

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
    e.x0 = std::min(e.x0, v.transform.translation.x), e.x1 = std::max(e.x1, v.transform.translation.x);
    e.y0 = std::min(e.y0, v.transform.translation.y), e.y1 = std::max(e.y1, v.transform.translation.y);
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
    } else if (door.opening() > 0.3) {  // 열린 문: 한쪽 (+y) 으로 벽 밖으로 나온다
      ++open;
      CHECK(e.y1 > wall / 2.0 + 0.2);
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

SRF_TEST(wall_segment_finish_differs_by_seed) {
  const auto make = [](unsigned seed) -> std::unique_ptr<srf_simulator::WorldObject> {
    return std::make_unique<srf_simulator::WallSegment>(3.0, 0.12, 2.6, std::array<double, 3>{0.85, 0.84, 0.8}, seed);
  };
  CHECK(variation::distinct_looks(make, 8) >= 5);
}
