// 시뮬 3D 라이다 (sensors/lidar_3d.hpp): 무늬 (화각 · 시각 · 비반복) 와 광선 (벽돌 방의 벽 거리 · 필드 꼴 · 움직이는 장 안의 자세)
#include <cmath>
#include <cstring>
#include <set>

#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_simulator/sensors/lidar_3d.hpp"
#include "srf_simulator/world.hpp"

#include "test_framework.hpp"
#include "world_file.hpp"

namespace {
using srf_simulator::sensors::Lidar3dOptions;
using srf_simulator::sensors::SensorPose;

float field(const srf_engine::msgs::PointCloud2& cloud, std::size_t i, std::uint32_t offset) {
  float v = 0.0F;
  std::memcpy(&v, cloud.data.data() + i * cloud.point_step + offset, 4);
  return v;
}
}  // namespace

// 무늬: 광선 수 · 높이 범위 (-7 ~ 52°) · 시각 (0 ~ 1/rate, 늘어난다) · 다음 장은 다른 방향 (비반복), Rings 는 같은 방향
SRF_TEST(lidar_3d_pattern_covers_fov_in_time_order) {
  Lidar3dOptions o;
  const auto a = srf_simulator::sensors::lidar_pattern(o, 0), b = srf_simulator::sensors::lidar_pattern(o, 1);
  CHECK_EQ(static_cast<std::size_t>(o.points_per_scan), a.size());
  double lo = 90, hi = -90;
  bool ordered = true;
  for (std::size_t i = 0; i < a.size(); ++i) {
    const double e = std::asin(a[i].dir[2]) * 180.0 / M_PI;
    lo = std::min(lo, e), hi = std::max(hi, e);
    if (i > 0 && a[i].time < a[i - 1].time) ordered = false;
  }
  CHECK(ordered);
  CHECK(lo >= -7.0 - 1e-6 && lo < -6.0);
  CHECK(hi <= 52.0 + 1e-6 && hi > 51.0);
  CHECK(a.back().time < 0.1F);
  CHECK(std::abs(a[0].dir[0] - b[0].dir[0]) + std::abs(a[0].dir[1] - b[0].dir[1]) > 1e-3);  // 비반복
  o.pattern = Lidar3dOptions::Pattern::Rings;
  o.rings = 16;
  const auto r0 = srf_simulator::sensors::lidar_pattern(o, 0), r1 = srf_simulator::sensors::lidar_pattern(o, 5);
  CHECK_EQ(r0.size(), r1.size());
  CHECK_NEAR(r0[7].dir[2], r1[7].dir[2], 1e-12);
  std::set<long> rings;
  for (const auto& r : r0) rings.insert(std::lround(std::asin(r.dir[2]) * 1800.0 / M_PI));
  CHECK_EQ(std::size_t{16}, rings.size());
}

// 광선: 벽돌 방 (남쪽 벽 y −1.5) 을 수평 광선으로 — 거리가 맞고, 필드가 x · y · z · intensity · time, 장 안에서 몸이 움직이면 뒤 광선은 새 자리에서 쏜다
SRF_TEST(lidar_3d_casts_against_world_physics) {
  using namespace srf_simulator;
  World room(world_file("brick-room"));
  room.step(0.01);
  RaySnapshot world(*room.physics());
  Lidar3dOptions o;
  o.noisy = false;
  o.pattern = Lidar3dOptions::Pattern::Rings;
  o.rings = 1, o.min_elevation_deg = o.max_elevation_deg = 0.0, o.points_per_scan = 360;
  const auto rays = sensors::lidar_pattern(o, 0);
  SensorPose start;
  start.t = {1.5, 0.0, 0.2};
  SensorPose later = start;
  later.t[0] = 1.0;  // 장 반쯤에 0.5 m 옮겼다
  const auto still = sensors::lidar_cast(world, rays, {{0.0, start}}, o, 3.0, 0);
  CHECK_EQ(std::size_t{5}, still.fields.size());
  CHECK(still.fields[4].name == "time");
  CHECK_EQ(20U, still.point_step);
  CHECK(still.width > 300U);  // 방 안: 거의 다 맞는다
  bool south = false;
  for (std::size_t i = 0; i < still.width; ++i) {
    const float x = field(still, i, 0), y = field(still, i, 4);
    if (std::abs(x) < 0.01F && y < 0.0F) south = true, CHECK_NEAR(-1.5, y, 0.02);  // 방위 270° = 남쪽 벽
  }
  CHECK(south);
  const auto moved = sensors::lidar_cast(world, rays, {{0.0, start}, {0.05, later}}, o, 3.0, 0);
  const auto range_at = [](const srf_engine::msgs::PointCloud2& cloud, bool west) {  // y ≈ 0 인 점의 x (동쪽 0° = 시각 0, 서쪽 180° = 시각 0.05)
    for (std::size_t i = 0; i < cloud.width; ++i)
      if (std::abs(field(cloud, i, 4)) < 0.01F && (field(cloud, i, 0) < 0.0F) == west) return static_cast<double>(field(cloud, i, 0));
    return 0.0;
  };
  CHECK_NEAR(range_at(still, false), range_at(moved, false), 1e-4);      // 옮기기 전 광선은 처음 자리에서
  CHECK_NEAR(range_at(still, true) + 0.5, range_at(moved, true), 0.01);  // 장 반 뒤 광선은 0.5 m 서쪽 자리에서 (서쪽 벽이 0.5 m 가깝다)
  const float last_time = field(moved, moved.width - 1, 16);
  CHECK(last_time > 0.09F && last_time < 0.1F);
}

// 로봇에 단 라이다는 제 통만 지나친다: 다른 로봇도, 아래를 보면 자기 상판도 본다
SRF_TEST(lidar_3d_sees_other_robots_and_its_own_body_but_not_its_housing) {
  using namespace srf_simulator;
  World world;
  world.enable_physics();
  const auto add = [&](double x) {
    auto* robot = static_cast<robots::WheeledRobot*>(world.add(std::make_unique<robots::WheeledRobot>(RobotConfig::load("package://srf_simulator/robots/turtlebot3_waffle_pi.yaml", with_simulator_package({})))));
    robot->move_to({x, 0.0, 0.0}, 0.0);
    return robot;
  };
  const auto* own = add(0.0);
  add(1.5);
  for (int i = 0; i < 50; ++i) world.step(0.01);
  Lidar3dOptions o;
  o.noisy = false;
  o.pattern = Lidar3dOptions::Pattern::Rings;
  o.rings = 1, o.min_elevation_deg = o.max_elevation_deg = 0.0, o.points_per_scan = 360;
  const int housing = world.physics()->body(own->name_prefix() + "base_scan");
  const auto at = world.physics()->body_pose(housing);
  SensorPose inside;
  inside.t = {at.x, at.y, at.z};  // 통 속: 통을 지나치지 않으면 모두 통에 맞는다
  RaySnapshot rays(*world.physics());
  const auto cloud = sensors::lidar_cast(rays, sensors::lidar_pattern(o, 0), {{0.0, inside}}, o, 0.0, 0, housing);
  CHECK(cloud.width > 3U);
  for (std::size_t i = 0; i < cloud.width; ++i) CHECK(field(cloud, i, 0) > 1.1F && field(cloud, i, 0) < 1.8F);  // 앞의 로봇만

  o.min_range = 0.02, o.min_elevation_deg = o.max_elevation_deg = -60.0;
  const auto down = sensors::lidar_cast(rays, sensors::lidar_pattern(o, 0), {{0.0, inside}}, o, 0.0, 0, housing);
  CHECK(down.width > 300U);
  for (std::size_t i = 0; i < down.width; ++i) CHECK(field(down, i, 8) > -0.15F);  // 바닥 (17 cm 아래) 이 아니라 제 상판
}
