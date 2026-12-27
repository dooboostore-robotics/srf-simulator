// 이 라이브러리의 로봇마다: 읽히고, 물리에서 터지지 않고, 팔은 시킨 자세로 가고, 다리로 서는 것은 서 있는다
#include "test_framework.hpp"

#include <cmath>
#include <filesystem>
#include <set>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"

namespace {

using namespace srf_simulator;

const Paths kPaths = with_simulator_package({});

World world_of(const std::string& robot) {
  const std::string path = "/tmp/srf_test_library_robots.yaml";  // 글만 넘긴다
  return World(WorldConfig::load(path, kPaths, {{path, "robots: {it: {extends: package://srf_simulator/robots/" + robot + ".yaml}}\n"}}), robots::make_robot);
}

// 몸통 (자유 관절): 처음 높이에서 얼마나 · 얼마나 기울었나 (1 = 똑바로)
struct Trunk { double x, y, z, up; };
Trunk trunk(World& world) {
  const auto* d = world.physics()->data();
  const auto* m = world.physics()->model();
  for (int j = 0; j < m->njnt; ++j)
    if (m->jnt_type[j] == mjJNT_FREE) {
      const auto* q = d->qpos + m->jnt_qposadr[j];
      return {q[0], q[1], q[2], 1.0 - 2.0 * (q[4] * q[4] + q[5] * q[5])};
    }
  return {};
}
void push(World& world, double speed) {  // 옆에서 민다: 몸통에 갑자기 준 속도
  auto* d = const_cast<mjData*>(world.physics()->data());
  const auto* m = world.physics()->model();
  for (int j = 0; j < m->njnt; ++j) if (m->jnt_type[j] == mjJNT_FREE) d->qvel[m->jnt_dofadr[j] + 1] += speed;
}
void run(World& world, double seconds) { for (int i = 0; i < seconds * 100; ++i) world.step(0.01); }

}  // namespace

SRF_TEST(every_robot_of_the_library_runs) {
  std::set<std::string> names;
  for (const auto& file : std::filesystem::directory_iterator(kPaths.packages.at("srf_simulator") + "/robots"))
    if (file.path().extension() == ".yaml") names.insert(file.path().stem().string());
  CHECK(names.size() >= 17);
  for (const auto& name : names) {
    World world = world_of(name);
    run(world, 2.0);
    const auto* physics = world.physics();
    bool finite = true;
    for (int i = 0; i < physics->model()->nq; ++i) finite = finite && std::isfinite(physics->data()->qpos[i]);
    for (int i = 0; i < physics->model()->nv; ++i) finite = finite && std::abs(physics->data()->qvel[i]) < 1.0;
    if (!finite) std::printf("  %s: 가만히 있지 않는다\n", name.c_str());
    CHECK(finite);
  }
}

SRF_TEST(robots_on_legs_stand_and_take_a_push) {
  for (const std::string name : {"spot", "spot_arm", "go2", "g1", "h1", "atlas", "microduck"}) {
    World world = world_of(name);
    world.step(0.01);  // 첫 걸음에 물리가 생긴다
    const Trunk start = trunk(world);
    run(world, 10.0);
    const Trunk stood = trunk(world);
    run(world, 5.0);
    CHECK(std::hypot(trunk(world).x - stood.x, trunk(world).y - stood.y) < 0.005);  // 미끄러져 가지 않는다
    push(world, name == "microduck" ? 0.1 : 0.3);
    run(world, 5.0);
    const Trunk pushed = trunk(world);
    std::printf("  %s: 처음 %.3f → %.3f m (%.3f, %.3f), 똑바로 %.4f. 밀고 나서 %.3f m, %.4f\n", name.c_str(), start.z, stood.z, stood.x, stood.y, stood.up, pushed.z, pushed.up);
    CHECK(std::abs(stood.z - start.z) < 0.05 && stood.up > 0.99);
    CHECK(std::abs(pushed.z - stood.z) < 0.05 && pushed.up > 0.98);
  }
}

SRF_TEST(arms_of_the_library_go_where_they_are_told) {
  for (const std::string name : {"panda", "so101", "openarm"}) {
    World world = world_of(name);
    auto* app = dynamic_cast<robots::ArmRobot*>(world.find("it"));
    app->set_manual_arm(false);
    auto goal = app->arm_state().position;
    for (std::size_t i = 0; i < app->arm().joint_count(); ++i) goal[i] = app->arm().lower()[i] + 0.4 * (app->arm().upper()[i] - app->arm().lower()[i]);
    app->set_arm_command(goal);
    run(world, 5.0);
    const auto now = app->arm_state().position;
    for (std::size_t i = 0; i < app->arm().joint_count(); ++i) {
      if (std::abs(goal[i] - now[i]) > 0.05) std::printf("  %s %s: %.3f, 목표 %.3f\n", name.c_str(), app->arm().names()[i].c_str(), now[i], goal[i]);
      CHECK_NEAR(goal[i], now[i], 0.05);
    }
  }
}
