// 로봇의 물성 (트윈의 31 값) 이 설정의 칸으로 먹는가: 도는 중에 바꾼 것 = 처음부터 그 값으로 만든 것
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <mujoco/mjxmacro.h>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;
using Robot = robots::ArmRobot;

namespace {

const Packages kPackages = with_simulator_package({});

std::unique_ptr<SimulatorRobot> make(const ObjectConfig& body, const RobotConfig& config) {
  auto robot = std::make_unique<Robot>(body, config);
  robot->set_manual_arm(false);
  return robot;
}

std::string write(const std::string& name, const std::string& text) {
  const auto path = std::filesystem::temp_directory_path() / ("srf_dials_" + name);
  std::ofstream(path) << text;
  return path.string();
}

// 트윈의 보통 로봇: 둥근 바퀴면, 늦음
const std::string kRobot = R"(
objects:
  robot1:
    extends: package://srf_simulator/robots/turtlebot3_manipulation.yaml
    objects:
      wheel_left_link: {shape: ellipsoid, friction: 0.8}
      wheel_right_link: {shape: ellipsoid, friction: 0.8}
      link2: {joint: {friction: 0.1}}
      link3: {joint: {friction: 0.1}}
      link4: {joint: {friction: 0.1}}
      link5: {joint: {friction: 0.1}}
robots:
  pak: {extends: package://srf_simulator/robots/turtlebot3_manipulation_robot.yaml, object: robot1, command_delay: 0.03, status_delay: 0.015}
)";

WorldConfig with(const std::string& cells) {
  WorldConfig config = WorldConfig::load(write("world.yaml", kRobot), kPackages);
  if (!cells.empty()) config.apply(PhysicsConfig::load(write("cells.yaml", cells), kPackages));
  return config;
}

struct Cell {
  std::string name, yaml;
  bool rebuilds = false;
};
std::string on(const std::string& name, const std::string& value) { return name + ": " + value; }
std::string links(const std::vector<std::string>& all) {
  std::string out = "objects: {turtlebot3_manipulation: {objects: {";
  for (std::size_t i = 0; i < all.size(); ++i) out += (i > 0 ? ", " : "") + all[i];
  return out + "}}}\n";
}
std::string robot(const std::string& value) { return "robots: {turtlebot3_manipulation_robot: {" + value + "}}\n"; }

std::vector<Cell> cells() {
  std::vector<Cell> out{
      {"wheel_left_ratio", robot("drive: {left: {speed_ratio: 1.03}}")},
      {"wheel_right_ratio", robot("drive: {right: {speed_ratio: 0.97}}")},
      {"wheel_left_radius", links({on("wheel_left_link", "{radius: 0.0338}")}), true},
      {"wheel_right_radius", links({on("wheel_right_link", "{radius: 0.0322}")}), true},
      {"wheel_separation", links({on("wheel_left_link", "{pose: {y: 0.147}}"), on("wheel_right_link", "{pose: {y: -0.147}}")}), true},
      {"wheel_damping", links({on("wheel_left_link", "{joint: {damping: 0.09}}"), on("wheel_right_link", "{joint: {damping: 0.09}}")})},
      {"floor_friction", links({on("wheel_left_link", "{friction: 0.55}"), on("wheel_right_link", "{friction: 0.55}")})},
      {"base_mass", links({on("base_link", "{mass: 1.57884604}")})},                                                                                               // URDF × 1.15
      {"arm_mass", links({on("link2", "{mass: 0.1082475207}"), on("link3", "{mass: 0.152360087}"), on("link4", "{mass: 0.146020182}")})},                                   // × 1.1
      {"gripper_mass", links({on("link5", "{mass: 0.1604688176}"), on("gripper_left_link", "{mass: 0.00112}"), on("gripper_right_link", "{mass: 0.00112}")})},  // × 1.12
      {"arm_torque_limit", links({on("link2", "{joint: {motor: {max_force: 0.4}}}"), on("link3", "{joint: {motor: {max_force: 0.4}}}"), on("link4", "{joint: {motor: {max_force: 0.4}}}"), on("link5", "{joint: {motor: {max_force: 0.4}}}")})},
      {"grip_force", links({on("gripper_left_link", "{joint: {motor: {max_force: 6}}}"), on("gripper_right_link", "{joint: {motor: {max_force: 6}}}")})},
      {"current_ratio", robot("current_ratio: 1.2")},
      {"command_delay", robot("command_delay: 0.06")},
      {"status_delay", robot("status_delay: 0.04")},
  };
  for (int i = 1; i <= 4; ++i) {
    const std::string joint = "joint" + std::to_string(i), child = "link" + std::to_string(i + 1);
    out.push_back({joint + "_gain", links({on(child, "{joint: {motor: {gain: 22}}}")})});
    out.push_back({joint + "_friction", links({on(child, "{joint: {friction: 0.2}}")})});
    out.push_back({joint + "_damping", links({on(child, "{joint: {damping: 0.12}}")})});
    out.push_back({joint + "_zero", links({on(child, "{joint: {encoder: {offset: 0.02}}}")})});
  }
  return out;
}

// 두 모델에서 가장 다른 칸 (상대 차이). 수가 다르면 무한대
double difference(const mjModel* m, const mjModel* other, std::string& where) {
  double most = 0.0;
  const auto see = [&](const char* name, double a, double b) {
    const double d = std::abs(a - b) / std::max({1.0, std::abs(a), std::abs(b)});
    if (d > most && std::string(name).rfind("name", 0) != 0) most = d, where = name;  // 이름표 (names, names_map) 는 만든 차례를 따른다
  };
  if (mj_sizeModel(m) != mj_sizeModel(other)) return where = "크기", INFINITY;
  MJMODEL_POINTERS_PREAMBLE(m)
#define X(type, name, nr, nc)                                             \
  for (int i = 0; i < static_cast<int>(m->nr) * static_cast<int>(nc); ++i) \
    see(#name, static_cast<double>(m->name[i]), static_cast<double>(other->name[i]));
  MJMODEL_POINTERS
#undef X
  see("meaninertia", m->stat.meaninertia, other->stat.meaninertia);
  return most;
}

// 같은 명령에 걸음마다: 몸 · 관절의 참값과 모터 보드가 읽는 값
std::vector<double> drive(World& world, int steps) {
  auto& body = dynamic_cast<Robot&>(*world.find("robot1"));
  std::vector<double> out;
  for (int i = 0; i < steps; ++i) {
    if (i == 0) body.set_command({{0.15, 0.0, 0.0}, {0.0, 0.0, 0.6}}), body.set_arm_command({0.4, -0.6, 0.4, 0.5, 0.015});
    if (i == steps / 2) body.set_command({{0.1, 0.0, 0.0}, {0.0, 0.0, -0.8}}), body.set_arm_command({-0.3, 0.3, 0.1, 0.8, -0.005});
    world.step(0.01);
    const mjModel* m = world.physics()->model();
    out.insert(out.end(), world.physics()->data()->qpos, world.physics()->data()->qpos + m->nq);
    if (i < 5) continue;  // 늦게 닿는 값에 바꾸기 전 걸음의 것이 아직 있다
    const auto arm = body.arm_state();
    out.insert(out.end(), arm.position.begin(), arm.position.end()), out.insert(out.end(), arm.effort.begin(), arm.effort.end());
    for (const double v : {body.left_position(), body.right_position(), body.left_velocity(), body.right_velocity()}) out.push_back(v);
  }
  return out;
}
double apart(const std::vector<double>& a, const std::vector<double>& b) {
  double most = a.size() == b.size() ? 0.0 : INFINITY;
  for (std::size_t i = 0; i < std::min(a.size(), b.size()); ++i) most = std::max(most, std::abs(a[i] - b[i]));
  return most;
}
void compile(World& world) {
  std::string error;
  if (!world.physics()->compile(error)) throw std::runtime_error(error);
}
void copy_state(const World& from, World& to) {
  const mjModel* m = from.physics()->model();
  std::vector<mjtNum> state(static_cast<std::size_t>(mj_stateSize(m, mjSTATE_INTEGRATION)));
  mj_getState(m, from.physics()->data(), state.data(), mjSTATE_INTEGRATION);
  mj_setState(to.physics()->model(), to.physics()->data(), state.data(), mjSTATE_INTEGRATION);
}

}  // namespace

SRF_TEST(robot_dials_equal_a_fresh_robot) {
  World plain(with(""), make);
  plain.step(0.01);
  const auto usual = drive(plain, 200);
  const auto all = cells();
  CHECK_EQ(std::size_t{31}, all.size());
  for (const auto& cell : all) {
    const WorldConfig config = with(cell.yaml);
    World fresh(config, make), live(with(""), make), usual_model(with(""), make);
    fresh.step(0.01), live.step(0.01), usual_model.step(0.01);
    CHECK_EQ(cell.rebuilds, live.apply(config));
    compile(live);
    std::string where;
    const double model = difference(fresh.physics()->model(), live.physics()->model(), where);
    copy_state(fresh, live);
    const auto a = drive(fresh, 200), b = drive(live, 200);
    const double motion = apart(a, b), effect = apart(a, usual);
    std::printf("  %-20s 모델 %.1e (%s) 움직임 %.1e | 보통 로봇과 %.1e%s\n", cell.name.c_str(), model, where.c_str(), motion, effect, cell.rebuilds ? " | 다시 만든다" : "");
    CHECK(model < 1e-12);
    CHECK(motion < 1e-6);
    CHECK(effect > 1e-4);  // 죽은 칸이 아니다
    live.apply(with(""));  // 칸을 지우면 처음 로봇으로 돌아온다
    compile(live);
    CHECK(difference(usual_model.physics()->model(), live.physics()->model(), where) < 1e-12);
  }
}

SRF_TEST(robot_dial_survives_a_rebuild) {
  WorldConfig config = with(links({on("base_link", "{mass: 1.6}"), on("link3", "{joint: {friction: 0.2, motor: {gain: 22}}}"), on("wheel_left_link", "{friction: 0.55}")}));
  World world(with(""), make);
  world.step(0.01);
  CHECK(!world.apply(config));
  config.objects.push_back(ObjectConfig::load(kPackages.at("srf_simulator") + "/objects/box.yaml", kPackages));
  config.objects.back().pose = {2.0, 0.0};
  CHECK(world.apply(config));
  world.step(0.01);
  World fresh(config, make);
  fresh.step(0.01);
  std::string where;
  const double model = difference(fresh.physics()->model(), world.physics()->model(), where);
  if (model >= 1e-12) std::printf("  %s %.1e\n", where.c_str(), model);
  CHECK(model < 1e-12);
}

SRF_TEST(robot_drive_turns_the_wheels_it_names) {
  const auto turned = [](const std::string& left, const std::string& right) {
    WorldConfig config = with("");
    config.robots.front().left = left, config.robots.front().right = right;
    World world(config, make);
    auto& body = dynamic_cast<Robot&>(*world.find("robot1"));
    body.set_command({{0.0, 0.0, 0.0}, {0.0, 0.0, 0.5}});
    for (int i = 0; i < 100; ++i) world.step(0.01);
    return world.find("robot1")->pose.theta;
  };
  const double usual = turned("wheel_left_link", "wheel_right_link"), swapped = turned("wheel_right_link", "wheel_left_link");
  CHECK(usual > 0.3);
  CHECK_NEAR(-usual, swapped, 1e-3);
}

// 진짜처럼 구른다: 돌 때 바퀴가 헛돌지 않고, 모터의 가장 빠른 속도를 넘지 않고, 손으로 기울이면 바퀴가 돌아간 각과 상관없이 타이어의 모서리로 딛는다
SRF_TEST(a_provided_robot_turns_without_slip_and_stands_on_its_tire) {
  const auto config = [](double most) {
    auto out = WorldConfig::load(write("roll.yaml", "objects:\n  car: {extends: package://srf_simulator/robots/turtlebot3_waffle_pi.yaml}\nrobots:\n  car: {extends: package://srf_simulator/robots/turtlebot3_waffle_pi_robot.yaml, object: car, drive: {motor: {max_speed: " +
                                                       std::to_string(most) + "}}}\n"), kPackages);
    return out;
  };
  const auto wheeled = [](const ObjectConfig& body, const RobotConfig& robot) { return std::make_unique<robots::WheeledRobot>(body, robot); };
  World world(config(0.0), wheeled), slow(config(5.0), wheeled);
  auto& car = dynamic_cast<robots::WheeledRobot&>(*world.find("car"));
  world.step(0.5), car.set_command({{0.0, 0.0, 0.0}, {0.0, 0.0, 0.3}}), world.step(1.0);
  const double left = car.left_position(), right = car.right_position(), before = car.pose.theta;
  world.step(4.0);
  CHECK(std::abs(0.033 * (car.right_position() - right - car.left_position() + left) / (car.pose.theta - before) - 0.288) < 0.003);
  auto& tired = dynamic_cast<robots::WheeledRobot&>(*slow.find("car"));
  slow.step(0.5), tired.set_command({{0.5, 0.0, 0.0}, {}}), slow.step(2.0);
  CHECK(tired.right_velocity() > 4.5 && tired.right_velocity() < 5.05);
  for (int i = 0; i < 4; ++i) {
    car.hold(std::nullopt), car.set_command({{0.1, 0.0, 0.0}, {}}), world.step(0.13), car.set_command({});
    car.hold(ObjectPose{0.0, 0.0, 0.0, 0.6, 0.0, 0.0}), world.step(0.01);
    // 바퀴 가운데 (y 0.144, 높이 0.033) 에서 모서리까지: 옆으로 0.009, 아래로 0.033
    CHECK(std::abs(car.z - (0.153 * std::sin(0.6))) < 0.001);
  }
}

// 31 값을 모두 준 로봇이 physical-ai-ws 의 VariedTurtleBot (옛 길, 2026-12-25 에 잰 값) 과 같은 곳에 간다: 트윈이 맞춰 둔 값이 그대로 쓰인다
SRF_TEST(robot_cells_move_like_the_twin_they_came_from) {
  WorldConfig config = with("");
  for (const auto& cell : cells()) config.apply(PhysicsConfig::load(write("cells.yaml", cell.yaml), kPackages));
  World world(config, make);
  world.step(0.01);
  drive(world, 200);
  const auto& body = dynamic_cast<Robot&>(*world.find("robot1"));
  const auto arm = body.arm_state();
  const std::vector<double> now{body.pose.x, body.pose.y, body.pose.theta, body.left_position(), body.right_position(), arm.position[0], arm.position[1], arm.position[2], arm.position[3], arm.position[4], arm.effort[1], arm.effort[2]};
  const std::vector<double> old{0.2178147749, 0.0424873222, -0.2242893928, 7.5936549695, 6.2429301917, -0.2943666717, 0.3364963132, 0.4074385392, 0.7931769846, -0.0049993714, -0.4800000000, -0.4800000000};
  for (std::size_t i = 0; i < old.size(); ++i) CHECK_NEAR(old[i], now[i], 1e-7);
}
