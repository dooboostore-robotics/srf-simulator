// GOD 모드: 커서의 광선과 단추만으로 — 누르는 힘, 치는 충격, 집어 던지기, 관절 끌기, 바람, 지진, 떨어뜨리기
#include <chrono>
#include <cmath>

#include <mujoco/mujoco.h>

#include "srf_simulator/god.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "test_framework.hpp"

namespace {

using namespace srf_simulator;
using Tool = GodInput::Tool;

const std::string kBox = "{body_type: dynamic, mass: 1, friction: 0.5, shape: box, size: [0.2, 0.2, 0.2]}";
const std::string kPath = "/tmp/srf_test_god.yaml";

struct Scene {
  World world;
  std::shared_ptr<GodLink> link = std::make_shared<GodLink>();
  GodInput& in = link->input;
  WorldObject* god;

  explicit Scene(const std::string& objects) : world(WorldConfig::load(kPath, with_simulator_package({}), {{kPath, "objects:\n" + objects}})) {
    god = world.add(std::make_unique<God>(link));
    in.present = true;
    aim({0.0, 0.0, 3.0}, {0.0, 0.0, 0.0});
    run(0.5);
  }
  void aim(const std::array<double, 3>& from, const std::array<double, 3>& to) {
    const double dx = to[0] - from[0], dy = to[1] - from[1], dz = to[2] - from[2], length = std::sqrt(dx * dx + dy * dy + dz * dz);
    in.eye = from, in.look = {dx / length, dy / length, dz / length};
  }
  void run(double seconds) { for (double t = 0.0; t < seconds; t += 0.01) world.step(0.01); }
  const srf_engine::msgs::Pose2D& at(const std::string& name) { return world.find(name)->pose; }
};

}  // namespace

SRF_TEST(god_hand_only_points_until_it_presses_and_then_with_the_force_that_was_set) {
  Scene s("  box: " + kBox + "\n");
  s.aim({0.0, 0.0, 3.0}, {0.05, 0.02, 0.0});
  s.run(0.5);
  CHECK(std::abs(s.at("box").x) < 1e-3 && s.link->state.force == 0.0);
  for (const double force : {5.0, 40.0}) {
    s.in.strength = force, s.in.push = true;
    s.run(1.0);
    CHECK_NEAR(force, s.link->state.force, 0.1 * force);
    CHECK(std::abs(s.at("box").x) < 5e-3);
    s.in.push = false;
    s.run(0.3);
  }
  s.aim({-3.0, 0.0, 0.1}, {0.0, 0.0, 0.1});  // 옆에서: 미끄러질 만큼 (마찰 5 N) 세면 밀린다
  s.run(0.3);
  s.in.strength = 3.0, s.in.push = true;
  s.run(1.0);
  CHECK(std::abs(s.at("box").x) < 5e-3);
  s.in.strength = 15.0;
  s.run(1.0);
  CHECK(s.at("box").x > 0.03);
}

SRF_TEST(god_click_strikes_with_the_momentum_that_was_set) {
  Scene s("  can: {body_type: dynamic, mass: 1, friction: 0.1, shape: box, size: [0.2, 0.2, 0.2]}\n");
  s.aim({-3.0, 0.0, 0.1}, {0.0, 0.0, 0.1});
  s.run(0.3);
  double hand = 0.0;
  for (const auto tool : {Tool::Hand, Tool::Hammer}) {
    s.in.tool = tool, ++s.in.strikes;
    double fastest = 0.0, before = s.at("can").x;
    for (int i = 0; i < 40; ++i) {
      s.run(0.01);
      fastest = std::max(fastest, (s.at("can").x - before) / 0.01), before = s.at("can").x;
    }
    s.run(1.5);
    if (tool == Tool::Hand) hand = fastest, CHECK(fastest > 0.7 && fastest < 2.2);  // 2 N·s 를 1 kg 이 1 kg 에
    else CHECK(fastest > 2.0 * hand);
    s.aim({s.at("can").x - 3.0, 0.0, 0.1}, {s.at("can").x, 0.0, 0.1});
  }
}

SRF_TEST(god_hand_grabs_lifts_throws_and_cannot_lift_what_is_too_heavy) {
  Scene s("  box: " + kBox + "\n  safe: {body_type: dynamic, mass: 100, shape: box, size: [0.3, 0.3, 0.3], pose: {y: 2}}\n");
  s.aim({-1.0, 0.0, 3.0}, {0.0, 0.0, 0.2});
  s.run(0.3);
  s.in.grab = true;
  s.run(1.0);
  CHECK_NEAR(1.0, s.link->state.held, 1e-6);
  CHECK_NEAR(0.15, s.world.find("box")->z, 0.03);
  s.in.lift = 0.5;
  s.run(1.0);
  CHECK_NEAR(0.65, s.world.find("box")->z, 0.05);
  for (int i = 0; i < 30; ++i) s.aim({-1.0, 0.0, 3.0}, {0.03 * i, 0.0, 0.2}), s.run(0.01);  // 3 m/s 로 휘두르다 놓는다
  s.in.grab = false;
  s.run(1.5);
  CHECK(s.at("box").x > 1.2 && s.world.find("box")->z < 0.05 && s.link->state.held == 0.0);
  s.aim({-1.0, 2.0, 3.0}, {0.0, 2.0, 0.3});
  s.run(0.3);
  s.in.grab = true, s.in.lift = 1.0;
  s.run(1.0);
  CHECK(s.link->state.too_heavy && s.world.find("safe")->z < 0.02);
  s.in.strength = 200.0;
  s.run(1.0);
  CHECK(!s.link->state.too_heavy && s.world.find("safe")->z > 0.1);
}

SRF_TEST(god_hand_pulls_a_door_open_by_the_place_it_holds) {
  Scene s("  door: {extends: package://srf_simulator/objects/door.yaml}\n");
  const auto* physics = s.world.physics();
  int joint = -1;
  for (int j = 0; j < physics->model()->njnt; ++j) if (physics->model()->jnt_type[j] == mjJNT_HINGE) joint = j;
  CHECK(joint >= 0);
  const auto angle = [&] { return physics->data()->qpos[physics->model()->jnt_qposadr[joint]]; };
  // 문짝의 경첩에서 먼 쪽을 잡아 앞으로
  const int body = physics->model()->jnt_bodyid[joint];
  const double hinge_x = physics->data()->xpos[3 * body], hinge_y = physics->data()->xpos[3 * body + 1], leaf_x = physics->data()->subtree_com[3 * body];
  const double far_x = hinge_x + 1.6 * (leaf_x - hinge_x);
  s.aim({far_x, hinge_y + 2.0, 2.2}, {far_x, hinge_y, 1.0});
  s.run(0.3);
  const double before = angle();
  s.in.grab = true;
  s.run(0.1);
  CHECK(s.link->state.held > 0.0);
  for (int i = 0; i < 100; ++i) s.aim({far_x, hinge_y + 2.0, 2.2}, {far_x, hinge_y + 0.005 * i, 1.0}), s.run(0.01);
  CHECK(std::abs(angle() - before) > 0.3);
}

SRF_TEST(god_wind_pushes_what_it_reaches_and_not_what_stands_behind) {
  Scene s("  front: {body_type: dynamic, mass: 2, friction: 0.3, shape: box, size: [0.2, 0.4, 0.4]}\n"
          "  behind: {body_type: dynamic, mass: 2, friction: 0.3, shape: box, size: [0.1, 0.1, 0.1], pose: {x: 0.6}}\n"
          "  aside: {body_type: dynamic, mass: 2, friction: 0.3, shape: box, size: [0.2, 0.2, 0.2], pose: {y: 2}}\n");
  s.in.tool = Tool::Wind;
  s.aim({-3.0, 0.0, 1.0}, {-0.1, 0.0, 0.2});
  s.run(0.5);
  s.in.push = true;
  s.run(0.12);
  CHECK(std::abs(s.at("behind").x - 0.6) < 5e-3);
  s.run(1.0);
  CHECK(s.at("front").x > 0.1 && std::abs(s.at("aside").y - 2.0) < 1e-3);
  s.in.push = false;
  s.run(1.0);
  const double stopped = s.at("front").x;
  s.run(0.5);
  CHECK_NEAR(stopped, s.at("front").x, 0.01);  // 바람이 그쳤다
}

SRF_TEST(god_shakes_the_ground_and_leaves_the_world_as_it_was) {
  Scene s("  tower: {body_type: dynamic, mass: 1, shape: box, size: [0.1, 0.1, 0.8]}\n");
  s.in.tool = Tool::Quake, s.in.strength = 60.0;
  s.run(0.5);
  CHECK(s.world.find("tower")->z < 0.01 && std::abs(s.at("tower").x) < 0.01);
  s.in.push = true;
  s.run(2.0);
  const auto& q = s.world.find("tower")->orientation;
  CHECK(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]) < 0.5);  // 넘어졌다
  s.in.push = false;
  s.run(0.1);
  CHECK(s.world.physics()->model()->opt.gravity[0] == 0.0);
  const int bodies = s.world.physics()->model()->nbody;
  CHECK(s.world.config().objects.size() == 1);  // 손은 파일에 안 적힌다
  s.world.remove(s.god);
  s.run(0.1);
  CHECK(s.world.physics()->model()->nbody == bodies - 2 && s.world.physics()->model()->nu == 0 && s.world.physics()->model()->neq == 0);
}

SRF_TEST(god_drops_things_where_it_points) {
  Scene s("  table: {body_type: static, shape: box, size: [1, 1, 0.5]}\n");
  auto can = ObjectConfig::load("package://srf_simulator/objects/cardboard_box.yaml", with_simulator_package({}));
  can.name = "cardboard_box";
  s.in.tool = Tool::Drop, s.in.object = std::make_shared<const ObjectConfig>(can);
  s.aim({-2.0, 0.0, 3.0}, {0.1, 0.0, 0.5});
  s.run(0.1);
  s.in.strikes += 1;
  s.run(0.05);
  CHECK(s.world.find("cardboard_box_1") != nullptr && s.world.find("cardboard_box_1")->z > 0.9);
  s.aim({-2.0, 0.0, 3.0}, {2.0, 0.0, 0.0});
  s.run(0.1);
  s.in.strikes += 1;
  s.run(1.5);
  CHECK_NEAR(0.5, s.world.find("cardboard_box_1")->z, 0.02);
  CHECK_NEAR(0.0, s.world.find("cardboard_box_2")->z, 0.02);
  CHECK(s.world.config().objects.size() == 3);
}

SRF_TEST(god_hand_dents_a_soft_can) {
  Scene s("  can: {extends: package://srf_simulator/objects/coca_cola_can_soft.yaml}\n"
          "  wall: {body_type: static, shape: box, size: [0.1, 1, 0.5], pose: {x: 0.085}}\n");
  const auto* model = s.world.physics()->model();
  CHECK(model->nflex > 0);
  s.aim({-1.5, 0.0, 0.06}, {0.0, 0.0, 0.06});
  s.run(0.3);
  const auto squeeze = [&] {  // 껍질 꼭짓점이 처음 모습에서 가장 많이 들어간 깊이
    double deep = 0.0;
    const auto* now = s.world.physics()->data();
    const auto* m = s.world.physics()->model();
    for (int j = 0; j < m->njnt; ++j) if (m->jnt_type[j] == mjJNT_SLIDE && m->jnt_bodyid[j] != s.world.physics()->body("god")) deep = std::max(deep, std::abs(now->qpos[m->jnt_qposadr[j]]));
    return deep;
  };
  const double before = squeeze();
  s.in.strength = 30.0, s.in.push = true;
  double most = 0.0;
  for (int i = 0; i < 40; ++i) s.run(0.01), most = std::max(most, squeeze());
  CHECK(most > before + 0.0005);
}

SRF_TEST(god_puts_down_a_slippery_and_a_rough_plate) {
  double slid[2];
  for (const bool slippery : {true, false}) {
    Scene s("  box: {body_type: dynamic, mass: 1, shape: box, size: [0.1, 0.1, 0.1], pose: {x: 5}}\n");
    s.in.tool = Tool::Drop;
    s.in.object = std::make_shared<const ObjectConfig>(ObjectConfig::load(std::string("package://srf_simulator/objects/") + (slippery ? "slippery" : "rough") + "_plate.yaml", with_simulator_package({})));
    s.run(0.1);
    ++s.in.strikes;
    s.run(0.1);
    auto* box = s.world.find("box");
    box->move_to({-0.3, 0.0, 0.0}, 0.004);
    s.run(0.5);
    s.aim({-3.0, 0.0, 0.05}, {0.0, 0.0, 0.05});
    s.in.tool = Tool::Hand, s.in.strength = 20.0;
    s.run(0.3);
    ++s.in.strikes;
    s.run(0.6);
    slid[slippery ? 0 : 1] = box->pose.x + 0.3;
  }
  CHECK(slid[0] > 0.15 && slid[1] < 0.07);  // 거친 판에서는 밀리지 않고 걸려 넘어진다
}

SRF_TEST(god_water_hits_things_and_goes_away) {
  Scene s("  cup: {body_type: dynamic, mass: 0.02, friction: 0.1, shape: box, size: [0.05, 0.05, 0.1]}\n  roof: {body_type: static, shape: box, size: [0.6, 0.6, 0.05], pose: {x: 3, z: 1}}\n");
  s.in.tool = Tool::Water;
  s.aim({-2.0, 0.0, 2.0}, {0.03, 0.0, 0.0});
  s.run(0.3);
  s.in.push = true;
  const auto drops = [&](double under) {  // 지금 떠 있거나 굴러다니는 방울
    int count = 0;
    const auto* data = s.world.physics()->data();
    for (int b = 1; b < s.world.physics()->model()->nbody; ++b)
      if (std::string(mj_id2name(s.world.physics()->model(), mjOBJ_BODY, b)).rfind("god_bead_", 0) == 0 && data->xpos[3 * b + 2] > -1.0 && data->xpos[3 * b + 2] < under) ++count;
    return count;
  };
  s.run(1.0);
  CHECK(drops(10.0) > 60);
  CHECK(std::hypot(s.at("cup").x, s.at("cup").y) > 0.02);  // 물줄기에 밀렸다
  s.in.tool = Tool::Rain;
  const auto begin = std::chrono::steady_clock::now();
  s.run(2.0);
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  CHECK(took < 2.0);  // 제때 돈다
  s.in.push = false;
  s.run(2.3);
  CHECK(drops(10.0) == 0);
}

SRF_TEST(a_light_can_thrown_about_does_not_break_the_world) {  // 13 g 의 캔이 아주 빨리 돌면 저 혼자 빨라져 온 세상의 계산이 깨졌다
  Scene s("  can: {extends: package://srf_simulator/objects/coca_cola_can.yaml, pose: {z: 1}}\n  box: " + kBox + "\n");
  auto* physics = s.world.physics();
  auto* data = physics->data();
  const int first = physics->model()->jnt_dofadr[physics->model()->body_jntadr[physics->model()->body_rootid[physics->body("can")]]];
  data->qvel[first + 3] = 700.0, data->qvel[first + 4] = 300.0, data->qvel[first + 5] = 900.0, data->qvel[first + 2] = 10.0;
  double fastest = 0.0;
  for (int i = 0; i < 300; ++i) {
    s.run(0.01);
    for (int k = 0; k < physics->model()->nv; ++k) fastest = std::max(fastest, std::abs(physics->data()->qvel[k]));
  }
  CHECK(fastest < 101.0);
  CHECK(physics->data()->warning[mjWARN_BADQACC].number == 0);
}
