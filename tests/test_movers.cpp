// 정해진 길로 가는 물건 (path) · 되돌리는 벨트 (recycle) · 관절을 굳힌 물건 (articulated: false)
#include <cmath>
#include <ctime>

#include <mujoco/mujoco.h>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

namespace {

using namespace srf_simulator;

const Packages kPackages = with_simulator_package({});
const std::string kObjects = "package://srf_simulator/objects/";
const std::string kRobot = "{extends: package://srf_simulator/robots/turtlebot3_manipulation.yaml, pose: ";
const std::string kRobots = "robots:\n  one: {extends: package://srf_simulator/robots/turtlebot3_manipulation_robot.yaml, object: robot}\n";
const std::string kPath = "/tmp/srf_test_movers.yaml";  // 글만 넘긴다

World world_of(const std::string& yaml) {
  return World(WorldConfig::load(kPath, kPackages, {{kPath, yaml}}), robots::make_robot);
}

bool finite(World& world) {
  const auto* physics = world.physics();
  for (int i = 0; i < physics->model()->nq; ++i) if (!std::isfinite(physics->data()->qpos[i])) return false;
  return true;
}

double cpu_ms() {
  timespec t{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
  return static_cast<double>(t.tv_sec) * 1e3 + static_cast<double>(t.tv_nsec) * 1e-6;
}

}  // namespace

SRF_TEST(mover_walks_the_path_of_the_world_and_repeats_exactly) {
  const std::string yaml = "seed: 5\nobjects:\n  one: {extends: " + kObjects + "worker.yaml, path: {speed: 1.0, points: [{x: 2, y: 0}, {x: 2, y: 1, wait: 1}, {x: 0, y: 0}]}}\n"
                           "  still: {extends: " + kObjects + "worker.yaml, pose: {y: 5}}\n"
                           "  truck: {extends: " + kObjects + "forklift.yaml, pose: {y: -5}, path: {speed: 1.0, loop: false, points: [{x: 1, y: -5}, {x: 0, y: -5, reverse: true}]}}\n";
  World world = world_of(yaml), again = world_of(yaml);
  double far = 0.0, up = 0.0, truck = 0.0, swing = 0.0;
  for (int i = 0; i < 1000; ++i) {
    world.step(0.01), again.step(0.01);
    const auto *one = world.find("one"), *other = again.find("one");
    CHECK(one->pose.x == other->pose.x && one->pose.y == other->pose.y && one->pose.theta == other->pose.theta);  // 비트까지
    far = std::max(far, one->pose.x), up = std::max(up, one->pose.y), truck = std::max(truck, world.find("truck")->pose.x);
    const auto* physics = world.physics();
    swing = std::max(swing, std::abs(physics->data()->qpos[physics->model()->jnt_qposadr[physics->joint("one/left_thigh/joint")]]));
  }
  CHECK_NEAR(2.0, far, 0.005);
  CHECK_NEAR(1.0, up, 0.005);
  CHECK_NEAR(1.0, truck, 0.005);
  CHECK_NEAR(0.0, world.find("truck")->pose.x, 0.005);  // 뒤로 돌아와 섰다 (loop: false)
  CHECK(std::abs(world.find("truck")->pose.theta) < 0.01 && swing > 0.2);
  CHECK(std::hypot(world.find("still")->pose.x, world.find("still")->pose.y - 5.0) < 0.001);
  // 설정으로 되돌아 나온다
  const WorldConfig saved = world.config();
  const auto& config = saved.objects.front();
  CHECK(config.path && config.path->points.size() == 3 && config.path->points[1].wait == 1.0 && config.path->speed == 1.0);
}

SRF_TEST(mover_stops_before_a_robot_and_goes_on) {
  World world = world_of("objects:\n  truck: {extends: " + kObjects + "forklift.yaml, path: {speed: 1.2, stop_distance: 1.6, loop: false, points: [{x: 8, y: 0}]}}\n  robot: " + kRobot + "{x: 6.0}}\n" + kRobots);
  for (int i = 0; i < 800; ++i) world.step(0.01);
  const auto *truck = world.find("truck"), *robot = world.find("robot");
  std::printf("  지게차가 x = %.2f 에 섰다, 로봇 x = %.3f\n", truck->pose.x, robot->pose.x);
  CHECK(truck->pose.x > 1.0 && truck->pose.x < 4.4);
  CHECK_NEAR(6.0, robot->pose.x, 0.02);
  world.physics()->place(world.find("robot")->body, {6.0, 5.0, world.find("robot")->z, {1.0, 0.0, 0.0, 0.0}});
  for (int i = 0; i < 800; ++i) world.step(0.01);
  CHECK_NEAR(8.0, truck->pose.x, 0.01);
}

SRF_TEST(mover_squeezing_a_robot_against_a_wall_never_throws_it) {  // 앞을 안 보게 해도 (stop_distance 0) 으깨거나 튕기지 않는다
  World world = world_of("objects:\n  wall: {extends: " + kObjects + "wall.yaml, size: [4, 0.2, 1], pose: {x: 5, yaw: 1.5708}}\n"
                         "  truck: {extends: " + kObjects + "forklift.yaml, path: {speed: 1.2, stop_distance: 0, loop: false, points: [{x: 4, y: 0}]}}\n  robot: " + kRobot + "{x: 4.6}}\n" + kRobots);
  double fastest = 0.0, highest = 0.0, tilt = 0.0;
  for (int i = 0; i < 1000; ++i) {
    const auto* robot = world.find("robot");
    const auto was = robot->pose;
    const double z = robot->z;
    world.step(0.01);
    if (i > 5) fastest = std::max(fastest, std::hypot(robot->pose.x - was.x, robot->pose.y - was.y, robot->z - z) / 0.01);
    highest = std::max(highest, robot->z), tilt = std::max(tilt, std::hypot(robot->orientation[1], robot->orientation[2]));
    CHECK(finite(world));
  }
  const auto *robot = world.find("robot"), *truck = world.find("truck");
  std::printf("  낀 로봇: 가장 빠를 때 %.2f m/s, 가장 높이 %.3f m, 기울기 %.2f, 끝 (%.2f, %.2f), 지게차 %.2f\n", fastest, highest, tilt, robot->pose.x, robot->pose.y, truck->pose.x);
  CHECK(fastest < 2.5 && highest < 0.15 && robot->pose.x < 4.9 && std::abs(robot->pose.y) < 1.5);
}

SRF_TEST(conveyor_recycle_brings_things_back_but_not_from_a_robot) {
  const std::string line = "  line:\n    body_type: static\n    shape: box\n    size: [3.0, 0.7, 0.8]\n    objects:\n      belt:\n        body_type: dynamic\n        mass: 11\n        friction: 0.5\n        pose: {z: 0.83}\n        shape: box\n        size: [3.0, 0.6, 0.03]\n"
                           "        joint: {type: prismatic, axis: [1, 0, 0], limit: {lower: -1, upper: 1}}\n        belt: {speed: 0.35, recycle: true}\n"
                           "  crate: {body_type: dynamic, mass: 1, shape: box, size: [0.5, 0.2, 0.2], pose: {x: 0.8, z: 0.862}}\n";
  World free = world_of("objects:\n" + line), held = world_of("objects:\n" + line + "  stand: {body_type: static, shape: box, size: [0.6, 0.6, 0.85], pose: {x: 1.92}}\n  robot: " + kRobot + "{x: 5}}\n" + kRobots);
  free.step(0.002), held.step(0.002);
  held.physics()->place(held.find("robot")->body, {1.74, 0.0, 0.852, {0.0, 0.0, 0.0, 1.0}});  // 벨트 끝의 받침 위, 앞이 상자 쪽
  held.physics()->place(held.find("crate")->body, {1.41, 0.0, 0.862, {1.0, 0.0, 0.0, 0.0}});  // 되돌리는 자리 (1.38) 를 지나 로봇에 닿아 있다
  double least = 1.0, most = 0.0;
  for (int i = 0; i < 400; ++i) {
    free.step(0.01), held.step(0.01);
    least = std::min(least, free.find("crate")->pose.x), most = std::max(most, held.find("crate")->pose.x);
  }
  std::printf("  로봇 %.2f\n", held.find("robot")->pose.x);
  std::printf("  되돌아온 자리 %.2f, 로봇에 닿은 것은 %.2f 까지\n", least, most);
  CHECK_NEAR(-1.38, least, 0.03);
  CHECK(most > 1.38 && held.find("crate")->pose.x > 1.38);  // 로봇에 닿은 것은 안 되돌린다
}

SRF_TEST(articulated_false_is_one_stiff_body_and_as_quick) {
  const auto chairs = [](bool articulated) {
    std::string yaml = "objects:\n";
    for (int i = 0; i < 20; ++i) yaml += "  chair_" + std::to_string(i) + ": {extends: " + kObjects + "office_chair.yaml, articulated: " + (articulated ? "true" : "false") + ", pose: {x: " + std::to_string(i % 5) + ", y: " + std::to_string(i / 5) + "}}\n";
    return yaml;
  };
  double took[2];
  int freedoms[2], contacts[2];
  for (const bool articulated : {false, true}) {
    World world = world_of(chairs(articulated));
    for (int i = 0; i < 100; ++i) world.step(0.01);
    const double start = cpu_ms();
    for (int i = 0; i < 100; ++i) world.step(0.01);
    took[articulated] = (cpu_ms() - start) / 100.0, freedoms[articulated] = world.physics()->model()->nv, contacts[articulated] = world.physics()->data()->ncon;
    CHECK(std::hypot(world.find("chair_7")->pose.x - 2.0, world.find("chair_7")->pose.y - 1.0) < 0.01);
    CHECK_NEAR(9.0, world.physics()->model()->body_subtreemass[world.physics()->body(dynamic_cast<const Solid*>(world.find("chair_7"))->body)], 0.01);
  }
  std::printf("  의자 20 개, 10 ms 걸음: 굳힘 %.2f ms (자유도 %d · 접촉 %d), 관절 %.2f ms (자유도 %d · 접촉 %d)\n", took[0], freedoms[0], contacts[0], took[1], freedoms[1], contacts[1]);
  CHECK_EQ(120, freedoms[0]);
  CHECK(took[0] < 0.5 * took[1]);
}

// 걷는 사람: 팔다리 관절이 간 거리 (walk) 로 흔들리고, 서면 제자리로 돌아간다. 문: 용수철 (stiffness) 이 position 으로 되돌린다
SRF_TEST(joints_walk_and_spring_back) {
  World world = world_of("objects:\n  one: {extends: " + kObjects + "worker.yaml, path: {points: [{x: 0, y: 0}, {x: 3, y: 0}], speed: 1.0}}\n"
                         "  door: {body_type: static, shape: box, size: [0.1, 0.1, 2], pose: {y: 5}, objects: {leaf: {body_type: dynamic, mass: 20, shape: box, size: [0.04, 0.9, 1.9], pose: {y: 0.55, z: 0.05}, joint: {type: revolute, axis: [0, 0, 1], limit: {lower: -2, upper: 2}, damping: 6, stiffness: 8, position: 0.4}}}}\n");
  std::string leg;
  for (const auto& object : world.objects()) if (const auto* solid = dynamic_cast<const Solid*>(object.get()); solid != nullptr && solid->config().joint && solid->config().joint->walk) leg = solid->name;
  CHECK(!leg.empty());
  world.step(0.01);
  const int door = mj_name2id(world.physics()->model(), mjOBJ_BODY, dynamic_cast<const Solid*>(world.find("door/leaf"))->body.c_str());
  const int hinge = world.physics()->model()->jnt_qposadr[world.physics()->model()->body_jntadr[door]];
  CHECK_NEAR(0.4, world.physics()->data()->qpos[hinge], 0.02);
  world.physics()->data()->qpos[hinge] = 1.4;  // 밀어 연다
  double low = 10.0, high = -10.0;
  for (int i = 0; i < 1200; ++i) {
    world.step(0.01);
    const int body = world.physics()->body(dynamic_cast<const Solid*>(world.find(leg))->body);
    const double angle = world.physics()->data()->qpos[world.physics()->model()->jnt_qposadr[world.physics()->model()->body_jntadr[body]]];
    low = std::min(low, angle), high = std::max(high, angle);
  }
  std::printf("  %s: %.2f – %.2f rad, 문 %.2f rad\n", leg.c_str(), low, high, world.physics()->data()->qpos[hinge]);
  CHECK(high - low > 0.3);
  CHECK_NEAR(0.4, world.physics()->data()->qpos[hinge], 0.05);
}

// animation: 뜻은 CSS 와 같다
SRF_TEST(an_animation_counts_its_rounds_like_css) {
  AnimationConfig a;
  a.keyframes = {{0.0, {{"", 0.0}}}, {1.0, {{"", 1.0}}}};
  a.timing_function = "linear", a.duration = 2.0, a.iteration_count = 1.5, a.direction = AnimationConfig::Direction::Alternate;
  const auto at = [&](double time) { const auto now = a.moment(time); return now ? a.value("", 0.0, now->progress) : -1.0; };
  CHECK_NEAR(0.5, at(1.0), 1e-6), CHECK_NEAR(0.75, at(2.5), 1e-6), CHECK_NEAR(-1.0, at(3.5), 1e-9);  // 다 돌면 놓는다
  a.fill_mode = AnimationConfig::FillMode::Both, a.delay = 1.0;
  CHECK_NEAR(0.0, at(0.5), 1e-6), CHECK_NEAR(0.5, at(9.0), 1e-6);
  a.iteration_count = 2.0, a.direction = AnimationConfig::Direction::Normal;
  CHECK_NEAR(1.0, at(9.0), 1e-6);  // 정수 바퀴의 끝 = to
  a.direction = AnimationConfig::Direction::Reverse;
  CHECK_NEAR(1.0, at(1.0), 1e-6), CHECK_NEAR(0.0, at(9.0), 1e-6);
  a.running = false;
  CHECK_NEAR(1.0, at(50.0), 1e-6);
  a.timing_function = "ease";
  CHECK_NEAR(0.8024, a.value("", 0.0, 0.5), 1e-3);
}

SRF_TEST(animations_move_joints_and_whole_objects) {
  World world = world_of("objects:\n"
                         "  fan: {body_type: static, shape: box, size: [0.1, 0.1, 1], objects: {blade: {body_type: dynamic, mass: 1, shape: box, size: [0.6, 0.05, 0.02], pose: {z: 1.2}, joint: {type: continuous, axis: [0, 0, 1]}, animation: {duration: 1, iteration_count: infinite, timing_function: linear, keyframes: {from: 0, to: 6.283185}}}}}\n"
                         "  lift: {body_type: dynamic, mass: 5, shape: box, size: [0.5, 0.5, 0.1], pose: {x: 3}, animation: {duration: 2, fill_mode: forwards, keyframes: {50%: {z: 0.2}, to: {z: 0.6, yaw: 1.0}}}}\n"
                         "  rider: {body_type: dynamic, mass: 1, shape: box, size: [0.1, 0.1, 0.1], pose: {x: 3, z: 0.1}}\n"
                         "  dropped: {body_type: dynamic, mass: 1, shape: box, size: [0.1, 0.1, 0.1], pose: {x: 6}, animation: {duration: 1, keyframes: {to: {z: 1}}}}\n");
  const auto z = [&](const char* name) { return world.find(name)->z; };
  world.step(0.01);
  const auto* m = world.physics()->model();
  const int dof = m->jnt_dofadr[m->body_jntadr[world.physics()->body(dynamic_cast<const Solid*>(world.find("fan/blade"))->body)]];
  double fastest = 0.0, slowest = 100.0, highest = 0.0;
  for (int i = 0; i < 300; ++i) {
    world.step(0.01);
    if (i > 5) fastest = std::max(fastest, world.physics()->data()->qvel[dof]), slowest = std::min(slowest, world.physics()->data()->qvel[dof]);
    highest = std::max(highest, z("dropped"));
  }
  CHECK_NEAR(6.283, fastest, 0.1), CHECK_NEAR(6.283, slowest, 0.1);  // 한 바퀴가 끝나 처음으로 가도 빠르기는 그대로다
  CHECK_NEAR(0.6, z("lift"), 0.01), CHECK_NEAR(1.0, world.find("lift")->pose.theta, 0.01);
  CHECK_NEAR(0.7, z("rider"), 0.02);                          // 얹힌 것이 따라 올라간다
  CHECK(highest > 0.9), CHECK_NEAR(0.0, z("dropped"), 0.02);  // fill_mode: none = 다 돌면 떨어진다
  const auto saved = world.config().objects;
  for (const auto& one : saved) if (one.name == "lift") CHECK_NEAR(0.0, one.pose.z, 1e-9), CHECK(one.animation && one.animation->keyframes.size() == 2);
}
