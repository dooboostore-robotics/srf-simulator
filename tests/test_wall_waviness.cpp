// 벽 면의 굴곡 (objects/wall_segment/wall_waviness.hpp): 크기 · 평탄도 한계 (DIN 18202 표 3) · seed · 가장자리, 카메라와 광선이 같은 굴곡 면을 보는지, 사무실 월드의 벽 · 문
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <vector>

#include "srf_simulator/objects/door/door.hpp"
#include "srf_simulator/objects/wall_segment/wall_segment.hpp"
#include "srf_simulator/objects/wall_segment/wall_waviness.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/worlds/maze_world.hpp"
#include "srf_simulator/worlds/office_world.hpp"
#include "test_framework.hpp"

namespace {
using namespace srf_simulator;
constexpr double kLength = 6.0, kThick = 0.1, kHeight = 2.6;
constexpr std::array<unsigned char, 6> kLidar{1, 0, 1, 0, 0, 0};  // sensors/lidar_3d.hpp 와 같은 그룹

// 원점의 벽 (y = ±5 cm 면) 하나를 1.5 m 앞 (−y 쪽) 에서 정면으로 찍어, 벽 위쪽 (z 1.4 ~ 2.4, 몰딩 · 띠가 없는 높이) 점들을 돌려준다 (x, y, z) — 잡음 없음
std::vector<Vec3f> photograph(double waviness, unsigned seed) {
  World world;
  world.add(std::make_unique<WallSegment>(kLength, kThick, kHeight, std::array<double, 3>{0.85, 0.84, 0.8}, seed, waviness), srf_engine::msgs::Pose2D{0, 0, 0});
  std::vector<render::Instance> instances;
  render::add_basic_world_instances(world, instances);
  render::Camera camera;
  camera.width = 424, camera.height = 240;
  camera.set_fov(1.5);
  camera.world_from_optical = render::Pose::scale_free_look({0, -1.5, 1.9}, {0, 0, 1.9});
  render::Frame frame;
  render::RenderOptions options;
  options.supersample = 1;
  render::render(camera, instances, render::Lighting{}, frame, options);
  std::vector<Vec3f> points;
  for (int v = 0; v < camera.height; ++v)
    for (int u = 0; u < camera.width; ++u) {
      const double z = frame.depth_mm[static_cast<std::size_t>(v * camera.width + u)] / 1000.0;
      const auto p = camera.world_from_optical.apply({(u + 0.5 - camera.cx) / camera.fx * z, (v + 0.5 - camera.cy) / camera.fy * z, z});
      if (z > 0.0 && p.z > 1.4 && p.z < 2.4) points.push_back({p.x, p.y, p.z});
    }
  return points;
}

// y = a + b x + c z 를 맞춘 잔차의 RMS (m)
double plane_rms(const std::vector<Vec3f>& points) {
  double m[3][4] = {};
  for (const auto& p : points) {
    const double row[4] = {1.0, p[0], p[2], p[1]};
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 4; ++j) m[i][j] += row[i] * row[j];
  }
  for (int i = 0; i < 3; ++i)  // 가우스 소거
    for (int k = 0; k < 3; ++k) {
      if (k == i) continue;
      const double f = m[k][i] / m[i][i];
      for (int j = 0; j < 4; ++j) m[k][j] -= f * m[i][j];
    }
  double sum = 0.0;
  for (const auto& p : points) {
    const double r = p[1] - (m[0][3] / m[0][0] + m[1][3] / m[1][1] * p[0] + m[2][3] / m[2][2] * p[2]);
    sum += r * r;
  }
  return std::sqrt(sum / static_cast<double>(points.size()));
}
}  // namespace

SRF_TEST(wall_waviness_stays_in_size_and_flatness_limits) {
  constexpr double kSize = WallWaviness::kFinishedWall;
  double peak = 0.0;
  std::array<double, 3> gap{};  // 자 길이 0.1 · 1 · 4 m 의 가장 큰 틈
  const std::array<double, 3> ruler{0.1, 1.0, 4.0}, limit{0.003, 0.005, 0.010};
  for (unsigned seed = 0; seed < 40; ++seed) {
    const WallWaviness waves(8.0, kThick, kSize, seed);
    for (const bool front : {false, true}) {
      CHECK_NEAR(0.0, waves.outward(front, 4.0, 1.0), 1e-12);  // 양 끝
      CHECK_NEAR(0.0, waves.outward(front, -4.0, 2.0), 1e-12);
      for (double z = 0.05; z < kHeight; z += 0.25) {
        for (double x = -4.0; x <= 4.0; x += 0.1) {
          peak = std::max(peak, std::abs(waves.outward(front, x, z)));
          for (std::size_t r = 0; r < ruler.size(); ++r) {
            if (x + ruler[r] > 4.0) continue;
            const double a = waves.outward(front, x, z), b = waves.outward(front, x + ruler[r], z);
            for (int k = 1; k < 10; ++k) gap[r] = std::max(gap[r], std::abs(waves.outward(front, x + ruler[r] * k / 10.0, z) - (a + (b - a) * k / 10.0)));
          }
        }
      }
    }
  }
  std::printf("       최대 %.1f mm · 자 0.1 / 1 / 4 m 의 틈 %.1f / %.1f / %.1f mm\n", 1e3 * peak, 1e3 * gap[0], 1e3 * gap[1], 1e3 * gap[2]);
  CHECK(peak <= kSize && peak > 0.6 * kSize);
  for (std::size_t r = 0; r < ruler.size(); ++r) CHECK(gap[r] <= limit[r]);
}

SRF_TEST(wall_waviness_depends_on_seed_only) {
  const auto a = WallWaviness(kLength, kThick, 0.005, 7).body(kHeight), same = WallWaviness(kLength, kThick, 0.005, 7).body(kHeight),
             other = WallWaviness(kLength, kThick, 0.005, 8).body(kHeight), flat = WallWaviness(kLength, kThick, 0.0, 7).body(kHeight);
  CHECK(a->positions == same->positions);
  CHECK(a->positions != other->positions);
  for (const auto& p : flat->positions) CHECK(std::abs(p[1]) < 0.05F + 1e-6F);
  // 굴곡 0 인 벽 조각은 메시가 아니라 곧은 상자 그대로다
  std::vector<RobotVisual> visuals;
  WallSegment(kLength, kThick, kHeight, {0.85, 0.84, 0.8}, 7).visuals(visuals);
  CHECK(std::any_of(visuals.begin(), visuals.end(), [](const RobotVisual& v) { return v.type == RobotVisualType::Box && v.size == std::array<double, 3>{kLength, kThick, kHeight}; }));
}

// 정면 깊이 그림의 평면 잔차: 평평한 벽은 깊이 눈금 (1 mm) 만, 굴곡진 벽은 굴곡 식으로 계산한 잔차와 같다
SRF_TEST(depth_camera_sees_the_wall_waviness) {
  CHECK(plane_rms(photograph(0.0, 3)) < 0.0005);
  for (const double size : {0.005, 0.010}) {
    const auto seen = photograph(size, 3);
    CHECK(seen.size() > 10000);
    const WallWaviness waves(kLength, kThick, size, 3);
    auto expected = seen;
    for (auto& p : expected) p[1] = -kThick / 2.0 - waves.outward(false, p[0], p[2]);
    const double rms = plane_rms(seen), rms_expected = plane_rms(expected);
    std::printf("       굴곡 ±%.0f mm: 평면 잔차 RMS %.2f mm (식 %.2f mm)\n", 1e3 * size, 1e3 * rms, 1e3 * rms_expected);
    CHECK(rms_expected > 0.1 * size);
    CHECK_NEAR(rms_expected, rms, 0.0004);
  }
}

// 광선 (라이다) 은 카메라와 같은 굴곡 면에 맞고, 부딪히는 몸은 곧은 상자 그대로다
SRF_TEST(lidar_rays_hit_the_wavy_surface_not_the_collision_box) {
  World world;
  world.enable_physics();
  world.add(std::make_unique<WallSegment>(kLength, kThick, kHeight, std::array<double, 3>{0.85, 0.84, 0.8}, 3, 0.01), srf_engine::msgs::Pose2D{0, 0, 0});
  world.step(0.01);
  const RaySnapshot rays(*world.physics());
  double worst = 0.0, deepest = 0.0;
  const WallWaviness waves(kLength, kThick, 0.01, 3);
  for (double x = -2.8; x < 2.8; x += 0.07)
    for (double z = 0.2; z < 2.5; z += 0.11) {
      const double out = waves.outward(false, x, z);
      worst = std::max(worst, std::abs(rays.ray({x, -1.0, z}, {0, 1, 0}, kLidar) - (1.0 - kThick / 2.0 - out)));
      deepest = std::min(deepest, out);
      CHECK_NEAR(1.0 - kThick / 2.0, rays.ray({x, -1.0, z}, {0, 1, 0}, {0, 0, 0, 1, 0, 0}), 1e-6);  // kCollisionGroup
    }
  std::printf("       광선과 식의 차 최대 %.2f mm · 가장 들어간 자리 %.1f mm\n", 1e3 * worst, 1e3 * deepest);
  CHECK(deepest < -0.003);  // 상자보다 들어간 자리도 광선이 닿는다 (상자가 가리지 않는다)
  CHECK(worst < 0.0006);    // 10 cm 격자로 나눈 만큼의 차
}

SRF_TEST(maze_walls_take_waviness_and_keep_their_places) {
  worlds::MazeWorld flat(0, 7), wavy(0, 7, 0.005);
  CHECK_EQ(flat.walls().size(), wavy.walls().size());
  for (std::size_t i = 0; i < flat.walls().size(); ++i) {
    const Wall &a = flat.walls()[i], &b = wavy.walls()[i];
    CHECK(a.center_x == b.center_x && a.center_y == b.center_y && a.half_x == b.half_x && a.half_y == b.half_y);
    CHECK(!a.mesh && b.mesh);
    for (const auto& p : b.mesh->positions) CHECK(std::abs(p[0]) <= b.half_x + 0.00501 && std::abs(p[1]) <= b.half_y + 0.00501 && p[2] > -1e-6 && p[2] < b.height + 1e-6);
  }
}

// 사무실: 같은 seed 면 같고 다르면 벽 · 문이 다르다. 문은 쉬는 각에 서 있고 (가구에 밀리지 않는다), 벽 끝 이음새에 틈이 없다
SRF_TEST(office_walls_and_doors_follow_the_seed) {
  const auto doors_of = [](const World& world) {
    std::vector<const Door*> doors;
    for (const auto& object : world.objects())
      if (const auto* door = dynamic_cast<const Door*>(object.get())) doors.push_back(door);
    return doors;
  };
  std::vector<std::vector<double>> openings;
  for (const unsigned seed : {1U, 1U, 2U, 3U, 42U}) {
    worlds::OfficeWorld office(seed, WallWaviness::kFinishedWall);
    const auto doors = doors_of(office);
    CHECK(doors.size() >= 3 && doors.size() <= 9);
    std::vector<double> rest;
    for (const auto* door : doors) rest.push_back(door->opening());
    openings.push_back(rest);
    for (int i = 0; i < 200; ++i) office.step(0.01);
    for (std::size_t i = 0; i < doors.size(); ++i) CHECK_NEAR(rest[i], doors[i]->opening(), 0.03);
    // 방 모서리 · 벽이 만나는 자리 (x, y 는 벽 가운데 선) 바로 옆을 비스듬히 쏴도 벽에 맞는다 (틈으로 새면 훨씬 멀다)
    const RaySnapshot rays(*office.physics());
    for (const auto& [x, y] : std::vector<std::pair<double, double>>{{-1, -1}, {29, -1}, {-1, 17}, {29, 17}, {-1, 7}, {29, 9}, {11, 7}, {19, 7}, {6, 9}, {13, 9}, {21, 9}, {6, 17}, {21, 17}}) {
      const double sx = x > 28.0 ? -1.0 : 1.0, sy = (y == 7 || y == 17) ? -1.0 : 1.0;  // 방 안쪽
      for (double offset = -0.03; offset <= 0.03; offset += 0.002) {
        const double hit = rays.ray({x + sx * 0.5 + offset, y + sy * 0.5 - offset, 1.5}, {-sx * M_SQRT1_2, -sy * M_SQRT1_2, 0}, kLidar);
        CHECK(hit < 0.5 * M_SQRT2);
      }
    }
  }
  CHECK(openings[0] == openings[1]);
  CHECK(openings[0] != openings[2] && openings[2] != openings[3]);
}
