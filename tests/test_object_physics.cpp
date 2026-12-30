// 물성 (object_physics.hpp): 바닥과의 값 · 패드와의 값이 서로 섞이지 않고, 비우면 물리가 그대로다
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;

namespace {

template <class T>
T with(std::optional<double> T::*field, double value, T out = {}) {
  out.*field = value;
  return out;
}
ObjectPhysics floor_friction(double value) {
  ObjectPhysics out;
  out.friction = value;
  return out;
}

class Brick final : public Solid {
 public:
  explicit Brick(SolidShape shape, double solid_mass = 0.3) : Solid(shape, 0.05, 0.05, shape == SolidShape::Sphere ? 0.1 : 0.06, solid_mass, {0.5, 0.5, 0.5}) {}
  [[nodiscard]] std::string kind() const override { return "brick"; }
};

struct Bench {
  World world{9.81, 0.3};
  Brick* brick = nullptr;
  explicit Bench(SolidShape shape = SolidShape::Box) {
    world.enable_physics();
    brick = static_cast<Brick*>(world.add(std::make_unique<Brick>(shape), srf_engine::msgs::Pose2D{0, 0, 0}));
    world.step(0.5);  // 바닥에 앉는다
  }
  [[nodiscard]] int joint() { return world.physics()->joint(brick->body + "_free"); }
  [[nodiscard]] mjtNum* position() { return world.physics()->data()->qpos + world.physics()->model()->jnt_qposadr[joint()]; }
  [[nodiscard]] mjtNum* velocity() { return world.physics()->data()->qvel + world.physics()->model()->jnt_dofadr[joint()]; }
  [[nodiscard]] double mass() { return world.physics()->model()->body_mass[world.physics()->body(brick->body)]; }
  // 1.5 m/s 로 밀어 3 초 동안 간 거리
  double slide() {
    world.step(0.002);  // 바뀐 물성을 컴파일한다
    const double from = position()[0];
    velocity()[0] = 1.5;
    world.step(3.0);
    return position()[0] - from;
  }
  // 0.5 m 위에서 놓아 처음 튄 높이
  double bounce() {
    world.step(0.002);
    const double rest = position()[2];
    position()[2] = rest + 0.5;
    velocity()[2] = 0.0;
    bool hit = false;
    double high = 0.0;
    for (int i = 0; i < 1000; ++i) {
      world.step(0.002);
      const bool rising = velocity()[2] > 0.0;
      if (hit && !rising) break;
      hit = hit || rising;
      if (hit) high = std::max(high, position()[2] - rest);
    }
    return high;
  }
};

// 두 패드 (미는 힘 4 N) 로 공중에 쥔 물건이 0.4 초 동안 내려간 거리
double grip_drop(const ObjectPhysics& object) {
  World world{9.81, 0.3};
  auto& physics = world.enable_physics();
  auto* brick = static_cast<Brick*>(world.add(std::make_unique<Brick>(SolidShape::Box), srf_engine::msgs::Pose2D{0, 0, 0}));
  for (const double side : {-1.0, 1.0}) {
    const std::string name = side < 0.0 ? "left" : "right";
    mjsBody* body = mjs_addBody(physics.world_body(), nullptr);
    mjs_setString(body->name, name.c_str());
    body->pos[0] = side * 0.061, body->pos[2] = 1.03;
    mjsGeom* pad = mjs_addGeom(body, nullptr);
    pad->type = mjGEOM_BOX, pad->size[0] = 0.01, pad->size[1] = 0.012, pad->size[2] = 0.015;
    pad->contype = kRobotContype, pad->conaffinity = kRobotConaffinity, pad->condim = 4, pad->friction[1] = 0.01, pad->solref[0] = 0.005;
    mjsJoint* joint = mjs_addJoint(body, nullptr);
    joint->type = mjJNT_SLIDE, joint->axis[0] = 1.0, joint->axis[2] = 0.0, joint->damping = 1.0;
    mjs_setString(joint->name, name.c_str());
    physics.add_grip_body(name);
  }
  physics.changed();
  world.step(0.002);
  brick->set_object_physics(object);
  world.step(0.002);
  mjData* data = physics.data();
  const mjModel* model = physics.model();
  const int free = physics.joint(brick->body + "_free");
  mjtNum* at = data->qpos + model->jnt_qposadr[free];
  at[2] = 1.0;
  for (int k = 0; k < 6; ++k) data->qvel[model->jnt_dofadr[free] + k] = 0.0;
  data->qfrc_applied[model->jnt_dofadr[physics.joint("left")]] = 4.0;
  data->qfrc_applied[model->jnt_dofadr[physics.joint("right")]] = -4.0;
  world.step(0.4);
  return 1.0 - at[2];
}

class Can final : public Solid {  // 굵기 66 mm
 public:
  Can(SolidShape shape, double solid_mass) : Solid(shape, 0.033, 0.033, 0.12, solid_mass, {0.5, 0.5, 0.5}) {}
  [[nodiscard]] std::string kind() const override { return "can"; }
};

// 손가락 둘을 끝까지 닫으라고 시킨다 (OpenArm 의 손: 손가락마다 1400 N/m, 이 캔에서 46 N). 손가락 하나가 파고든 깊이 (m)
double grip_depth(SolidShape shape, double mass, std::optional<double> stiffness) {
  World world{0.0, 0.3};
  auto& physics = world.enable_physics();
  auto* can = static_cast<Can*>(world.add(std::make_unique<Can>(shape, mass), srf_engine::msgs::Pose2D{0, 0, 0}));
  for (const double side : {-1.0, 1.0}) {
    const std::string name = side < 0.0 ? "left" : "right";
    mjsBody* body = mjs_addBody(physics.world_body(), nullptr);
    mjs_setString(body->name, name.c_str());
    body->pos[0] = side * 0.01, body->pos[2] = 0.06;  // 관절이 0 이면 두 안쪽 면이 가운데에서 만난다
    mjsGeom* pad = mjs_addGeom(body, nullptr);
    pad->type = mjGEOM_BOX, pad->size[0] = 0.01, pad->size[1] = 0.012, pad->size[2] = 0.03;
    pad->contype = kRobotContype, pad->conaffinity = kRobotConaffinity;
    mjsJoint* joint = mjs_addJoint(body, nullptr);
    joint->type = mjJNT_SLIDE, joint->axis[0] = side, joint->axis[2] = 0.0, joint->armature = 0.1, joint->stiffness = 1400.0, joint->damping = 28.0;
    mjs_setString(joint->name, name.c_str());
    physics.add_grip_body(name);
  }
  physics.changed();
  if (stiffness) can->set_object_physics(with(&ObjectPhysics::grip_stiffness, *stiffness));
  world.step(0.002);
  double* q[2];
  for (int k = 0; k < 2; ++k) q[k] = physics.data()->qpos + physics.model()->jnt_qposadr[physics.joint(k == 0 ? "left" : "right")], *q[k] = 0.034;
  world.step(1.0);
  return 0.033 - (*q[0] + *q[1]) / 2.0;
}

}  // namespace

SRF_TEST(object_physics_grip_stiffness_sets_the_depth_whatever_it_weighs) {
  for (const auto shape : {SolidShape::Box, SolidShape::Cylinder})
    for (const double mass : {0.004, 0.015, 0.3}) {
      const double soft = grip_depth(shape, mass, {}), hard = grip_depth(shape, mass, 3e4);
      std::printf("  %s %3.0f g: %.1f mm, with grip_stiffness 30000 %.2f mm\n", shape == SolidShape::Box ? "box" : "can", 1000 * mass, 1000 * soft, 1000 * hard);
      CHECK(soft > 0.005);
      CHECK_NEAR(shape == SolidShape::Box ? 0.00077 : 0.00045, hard, 0.0001);
    }
  CHECK(grip_depth(SolidShape::Box, 0.015, 1e4) > 2.0 * grip_depth(SolidShape::Box, 0.015, 3e4));
}

SRF_TEST(object_physics_floor_friction_sets_the_sliding_distance) {
  const auto distance = [](std::optional<double> friction, std::optional<double> ground) {
    Bench bench;
    if (ground) bench.world.set_ground_physics(with(&SurfacePhysics::friction, *ground));
    if (friction) bench.brick->set_object_physics(floor_friction(*friction));
    return bench.slide();
  };
  const auto expected = [](double friction) { return 1.5 * 1.5 / (2.0 * friction * 9.81); };
  std::cout << "slide: default " << distance({}, {}) << " (0.6: " << expected(0.6) << "), 0.2 " << distance(0.2, {}) << " (" << expected(0.2) << "), ground 0.2 " << distance({}, 0.2) << "\n";
  CHECK_NEAR(expected(0.6), distance({}, {}), 0.01);    // 비우면 지금 그대로: 물건의 0.6 이 바닥의 0.3 을 이긴다
  CHECK_NEAR(expected(0.2), distance(0.2, {}), 0.02);   // 바닥보다 미끄러운 값도 듣는다
  CHECK_NEAR(expected(0.2), distance({}, 0.2), 0.02);   // 자기 값이 없으면 바닥 값
  CHECK_NEAR(expected(0.4), distance(0.4, 0.2), 0.02);  // 자기 값이 이긴다
}

SRF_TEST(object_physics_floor_and_grip_friction_do_not_mix) {
  ObjectPhysics floor = floor_friction(0.05);
  floor.torsional_friction = 0.001;
  const ObjectPhysics grip = with(&ObjectPhysics::grip_friction, 0.15);
  const double plain = grip_drop({}), slipped = grip_drop(grip);
  std::cout << "grip drop: default " << plain << ", floor friction 0.05 " << grip_drop(floor) << ", grip_friction 0.15 " << slipped << "\n";
  CHECK(plain < 0.01);
  CHECK_EQ(plain, grip_drop(floor));  // 바닥 값은 쥔 것에 비트까지 그대로
  CHECK(slipped > 0.05);
  Bench a, b;
  b.brick->set_object_physics(grip);
  CHECK_NEAR(a.slide(), b.slide(), 1e-6);
}

SRF_TEST(object_physics_restitution_rolling_and_mass) {
  for (const double e : {0.0, 0.3, 0.6, 0.8}) {
    Bench bench(SolidShape::Sphere);
    ObjectPhysics ball;
    ball.restitution = e, ball.contact_time = 0.01;
    bench.brick->set_object_physics(ball);
    const double measured = std::sqrt(bench.bounce() / 0.5);
    std::cout << "restitution " << e << " -> " << measured << "\n";
    CHECK_NEAR(e, measured, 0.03);
  }
  // contact_time 을 안 적어도, 모양이 달라도 튀어 오른 높이가 맞다
  for (const auto shape : {SolidShape::Box, SolidShape::Cylinder, SolidShape::Sphere})
    for (const double e : {0.2, 0.3, 0.6, 0.8}) {
      Bench bench(shape);
      ObjectPhysics bouncy;
      bouncy.restitution = e;
      bench.brick->set_object_physics(bouncy);
      CHECK_NEAR(e, std::sqrt(bench.bounce() / 0.5), 0.04);
    }
  Bench free(SolidShape::Sphere), held(SolidShape::Sphere);
  ObjectPhysics ball;
  ball.rolling_friction = 0.005, ball.mass = 0.7;
  held.brick->set_object_physics(ball);
  const double far = free.slide(), near = held.slide();
  std::cout << "roll: default " << far << ", rolling_friction 0.005 " << near << "\n";
  CHECK(near < 0.5 * far);
  CHECK_NEAR(0.7, held.mass(), 1e-9);
  held.brick->set_object_physics({});  // 비우면 처음으로
  held.world.step(0.002);
  CHECK_NEAR(0.3, held.mass(), 1e-9);
  CHECK_EQ(0, static_cast<int>(held.world.physics()->model()->npair));
}

SRF_TEST(object_physics_walls_and_fixed_objects) {
  World world{9.81, 0.3};
  auto& physics = world.enable_physics();
  auto* plate = static_cast<Brick*>(world.add(std::make_unique<Brick>(SolidShape::Box, 0.0), srf_engine::msgs::Pose2D{0, 0, 0}));
  Wall wall;
  wall.center_x = 1.0, wall.half_x = 0.1, wall.half_y = 0.1;
  world.add_wall(wall);
  world.step(0.002);
  plate->set_object_physics(floor_friction(0.1));
  world.set_wall_physics(with(&SurfacePhysics::friction, 0.2));
  world.step(0.002);
  const auto count = [&](double friction, int priority) {
    const mjModel* m = physics.model();
    int found = 0;
    for (int g = 0; g < m->ngeom; ++g) found += m->geom_priority[g] == priority && m->geom_friction[3 * g] == friction ? 1 : 0;
    return found;
  };
  CHECK_EQ(1, count(0.1, 1));
  CHECK_EQ(1, count(0.2, 1));
  plate->set_object_physics({}), world.set_wall_physics({});
  world.step(0.002);
  CHECK_EQ(2, count(1.0, 0));  // 비우면 MuJoCo 의 기본값으로
  CHECK_THROWS_AS(plate->set_object_physics(with(&ObjectPhysics::mass, 1.0)), std::invalid_argument);
}

SRF_TEST(object_physics_rejects_out_of_range) {
  Bench bench;
  CHECK_THROWS_AS(bench.brick->set_object_physics(with(&ObjectPhysics::mass, 0.0)), std::invalid_argument);
  CHECK_THROWS_AS(bench.brick->set_object_physics(with(&ObjectPhysics::grip_friction, 0.0)), std::invalid_argument);
  CHECK_THROWS_AS(bench.world.set_ground_physics(with(&SurfacePhysics::friction, -0.1)), std::invalid_argument);
  CHECK_THROWS_AS(bench.world.set_ground_physics(with(&SurfacePhysics::contact_time, 0.001)), std::invalid_argument);
  CHECK_THROWS_AS(bench.world.set_wall_physics(with(&SurfacePhysics::restitution, 1.0)), std::invalid_argument);
  CHECK_THROWS_AS(bench.world.set_wall_physics(with(&SurfacePhysics::friction, std::nan(""))), std::invalid_argument);
}

// 적은 friction 은 바닥뿐 아니라 고정 물건 · 다른 물건 위에서도 듣는다: 적은 쪽이 안 적은 쪽을 이기고, 둘 다 적었으면 큰 값
SRF_TEST(object_physics_friction_works_on_other_objects) {
  const auto between = [](std::optional<double> brick, std::optional<double> table, double table_mass) {
    World world{9.81, 0.3};
    world.enable_physics();
    auto* below = static_cast<Brick*>(world.add(std::make_unique<Brick>(SolidShape::Box, table_mass), srf_engine::msgs::Pose2D{0, 0, 0}));
    auto* above = static_cast<Brick*>(world.add(std::make_unique<Brick>(SolidShape::Box), srf_engine::msgs::Pose2D{0, 0, 0}));
    if (table) below->set_object_physics(floor_friction(*table));
    world.step(0.002);
    const Physics& physics = *world.physics();
    world.physics()->data()->qpos[physics.model()->jnt_qposadr[physics.joint(above->body + "_free")] + 2] += 0.06;  // 얹는다
    world.step(0.3);
    if (brick) above->set_object_physics(floor_friction(*brick));  // 도는 중에 적어도
    world.step(0.1);
    double used = -1.0;
    const mjData* data = physics.data();
    for (int i = 0; i < data->ncon; ++i)
      if (physics.model()->geom_type[data->contact[i].geom1] != mjGEOM_PLANE && physics.model()->geom_type[data->contact[i].geom2] != mjGEOM_PLANE) used = data->contact[i].friction[0];
    return used;
  };
  for (const double mass : {0.0, 0.5}) {  // 고정 물건 · 움직이는 물건
    const double plain = between({}, {}, mass);
    CHECK(plain > 0.5);
    CHECK_NEAR(0.2, between(0.2, {}, mass), 1e-12);
    CHECK_NEAR(0.3, between({}, 0.3, mass), 1e-12);
    CHECK_NEAR(0.3, between(0.2, 0.3, mass), 1e-12);
    CHECK_NEAR(0.4, between(0.4, 0.3, mass), 1e-12);
  }
}

// 바닥과의 짝은 이름 순서로 적힌다. 주소 순서면 몸 하나에 형상이 여럿인 물건 (통) 에서 돌릴 때마다 푸는 순서가 달라, 같은 씨에서도 구르는 물건이 다른 데서 멈춘다
SRF_TEST(object_physics_pairs_do_not_stand_in_the_order_of_addresses) {
  const auto paths = with_simulator_package({});
  WorldConfig config;
  for (int i = 0; i < 2; ++i) {
    config.objects.push_back(ObjectConfig::load(srf_engine::yaml::resolve_path("package://srf_simulator/objects/wheelie_bin_small_can.yaml", "", paths), paths));
    config.objects.back().name = "bin_" + std::to_string(i), config.objects.back().pose.x = 2.0 * i;
  }
  World world(config);
  world.step(0.01);
  const mjModel* model = world.physics()->model();
  std::vector<std::pair<int, std::string>> parts;  // 몸 · 형상
  for (int i = 0; i < model->npair; ++i) {
    for (const int geom : {model->pair_geom1[i], model->pair_geom2[i]})
      if (model->geom_type[geom] != mjGEOM_PLANE) parts.emplace_back(model->geom_bodyid[geom], mj_id2name(model, mjOBJ_GEOM, geom));
  }
  CHECK(parts.size() > 11);  // object_geom_9 와 object_geom_10 이 한 몸에: 이름 순서와 만든 순서가 다르다
  CHECK(std::is_sorted(parts.begin(), parts.end()));
}

// 부딪히는 메시: 감싸는 볼록한 모양으로 눕고, 무게는 부피대로 나눈다. 적지 않으면 그리기만 한다
SRF_TEST(object_physics_mesh_pieces_collide) {
  const auto piece = [](double x) {
    SolidPart part;
    part.shape = SolidShape::Mesh, part.mesh = grid_box(0.02, 0.03, 0.01, 0.01), part.a = part.b = part.height = 0.0;
    part.x = x, part.z0 = 0.01;
    return part;
  };
  CHECK_NEAR(8 * 0.02 * 0.03 * 0.01, piece(0.0).mesh->volume(), 1e-9);
  WorldConfig config;
  ObjectConfig object;
  object.name = "bar", object.body_type = BodyType::Dynamic, object.physics.mass = 0.2, object.pose.z = 0.1;
  object.parts = {{"left", piece(-0.03)}, {"right", piece(0.03)}, {"skin", piece(0.0)}};
  object.parts[2].second.collides = false;
  config.objects.push_back(object);
  World world(config);
  world.step(1.0);
  const auto* model = world.physics()->model();
  const auto* data = world.physics()->data();
  const int body = model->nbody - 1;
  CHECK_NEAR(0.2, model->body_mass[body], 1e-9);
  CHECK_NEAR(0.01, data->xipos[3 * body + 2], 0.001);  // 가운데가 반 두께 위: 뚫지도 뜨지도 않는다
  CHECK_NEAR(0.0, data->xipos[3 * body], 0.002);
  int meshes = 0;
  for (int i = 0; i < model->ngeom; ++i) meshes += model->geom_type[i] == mjGEOM_MESH;
  CHECK_EQ(2, meshes);  // 그리기만 하는 것은 물리에 없다

  const auto file = std::filesystem::temp_directory_path() / "srf_simulator_open_mesh.yaml";
  std::ofstream(file.string() + ".obj") << "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
  std::ofstream(file) << "body_type: dynamic\nmass: 0.1\nparts: {flat: {shape: mesh, mesh: ./" << file.filename().string() << ".obj, collides: true}}\n";
  bool refused = false;
  try {
    (void)ObjectConfig::load(file.string(), {});
  } catch (const std::exception& error) {
    refused = std::string(error.what()).find("collides") != std::string::npos;
  }
  std::filesystem::remove(file), std::filesystem::remove(file.string() + ".obj");
  CHECK(refused);
}
