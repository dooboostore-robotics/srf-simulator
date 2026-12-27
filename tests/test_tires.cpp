// 눌리는 타이어 (drive.tire): 실린 무게만큼 눌리고, 몸이 그쪽으로 기울고, 구르는 거리가 준다
#include "test_framework.hpp"

#include <cmath>
#include <cstdio>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/mounts/drive_mount.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"

namespace {

using namespace srf_simulator;

struct Seen {
  Tire left, right;
  double z, roll, pitch, x, speed;  // speed: 몸이 떠는 빠르기
};

Seen run(const std::string& more, double seconds, double forward = 0.0, double turn = 0.0) {
  const std::string path = "/tmp/srf_test_tires.yaml";  // 글만 넘긴다
  World world(WorldConfig::load(path, with_simulator_package({}), {{path, "robots: {it: {extends: package://srf_simulator/robots/turtlebot3_waffle_pi.yaml, " + more + "}}\n"}}), robots::make_robot);
  auto* robot = dynamic_cast<robots::WheeledRobot*>(world.find("it"));
  robot->set_command({{forward, 0, 0}, {0, 0, turn}});
  for (int i = 0; i < seconds * 100; ++i) world.step(0.01);
  const auto tires = robot->tires();
  const auto [roll, pitch] = robot->base_tilt();
  Seen out{{}, {}, robot->z, roll, pitch, robot->pose.x, std::abs(world.physics()->data()->qvel[2])};
  if (!tires.empty()) out.left = tires.at("wheel_left_link"), out.right = tires.at("wheel_right_link");
  std::printf("  z %.5f, 기울기 %.5f %.5f, x %.4f, 떨림 %.1e | 왼 %.2f N %.3f mm %.0f kPa | 오른 %.2f N %.3f mm\n", out.z, out.roll, out.pitch, out.x, out.speed, out.left.load, 1e3 * out.left.deflection, out.left.pressure / 1e3, out.right.load, 1e3 * out.right.deflection);
  return out;
}

const std::string kSponge = "drive: {tire: {elasticity: 0.2, thickness: 0.01}}";
const std::string kLeaning = "body: {center_of_mass: [-0.064, 0.07, 0.047]}";

}  // namespace

SRF_TEST(a_tire_gives_way_under_its_load) {
  const Seen hard = run("drive: {}", 3.0), rubber = run("drive: {tire: {elasticity: 3, thickness: 0.004}}", 3.0), sponge = run(kSponge, 3.0);
  CHECK_NEAR(rubber.left.load, sponge.left.load, 0.2);  // 무게는 재료와 상관없다
  CHECK_NEAR(sponge.left.load, sponge.right.load, 0.2);
  CHECK(rubber.left.deflection > 5e-5 && rubber.left.deflection < 5e-4);  // 딱딱한 고무 바퀴는 거의 안 눌린다
  CHECK(sponge.left.deflection > 5.0 * rubber.left.deflection);
  // 무게 = E w / t · 4/3 · √(2 r) · δ^1.5
  const Tire& t = sponge.left;
  CHECK_NEAR(t.load, 0.2e6 * t.width / 0.01 * 4.0 / 3.0 * std::sqrt(2.0 * t.radius) * std::pow(t.deflection, 1.5), 0.01);
  CHECK(sponge.pitch > hard.pitch + 0.002);  // 바퀴가 앞에 있다: 앞이 내려간다
  for (const auto& seen : {hard, rubber, sponge}) CHECK(seen.speed < 1e-3);
}

SRF_TEST(the_loaded_side_goes_down) {
  const Seen seen = run(kSponge + ", " + kLeaning, 3.0);
  CHECK(seen.left.load > 1.5 * seen.right.load);
  CHECK(seen.left.deflection > seen.right.deflection);
  CHECK(seen.left.pressure > seen.right.pressure);
  CHECK(seen.roll < -0.002);  // 왼쪽이 낮다
}

SRF_TEST(a_flatter_tire_rolls_less_far) {
  const Seen hard = run("drive: {}", 5.0, 0.2), sponge = run(kSponge, 5.0, 0.2);
  CHECK_NEAR(sponge.x / hard.x, 1.0 - sponge.left.deflection / 3.0 / sponge.left.radius, 0.004);
  CHECK(std::abs(sponge.pitch) < 0.05);
  // 돌면 바깥 바퀴 (오른쪽) 로 무게가 옮겨간다
  const Seen turning = run(kSponge, 3.0, 0.25, 1.8);
  CHECK(turning.right.load > turning.left.load + 0.5);
}
