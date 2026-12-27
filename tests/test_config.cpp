// 설정 파일 (config/): 읽은 월드가 그대로 되살아나고, 잘못 적은 것은 자리를 말하며 멈춘다
#include <functional>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;
namespace fs = std::filesystem;

namespace {

const Paths kPaths = with_simulator_package({});
const std::string kWorlds = kPaths.packages.at("srf_simulator") + "/worlds/";

using robots::make_robot;

struct Folder {
  fs::path path = fs::temp_directory_path() / ("srf_config_" + std::to_string(std::hash<std::string>{}(std::to_string(reinterpret_cast<std::uintptr_t>(this)))));
  Folder() { fs::create_directories(path); }
  ~Folder() { fs::remove_all(path); }
  std::string write(const std::string& name, const std::string& text) const {
    std::ofstream(path / name) << text;
    return (path / name).string();
  }
};

// 그 글이 든 std::runtime_error 로 멈추는가
bool refuses(const std::string& yaml, const std::string& words) {
  const Folder folder;
  try {
    const World world(WorldConfig::load(folder.write("w.yaml", yaml), kPaths), make_robot);
  } catch (const std::runtime_error& error) {
    if (std::string(error.what()).find(words) != std::string::npos) return true;
    std::cerr << "다른 말: " << error.what() << "\n";
    return false;
  }
  std::cerr << "멈추지 않음: " << words << "\n";
  return false;
}

bool same_model(const World& a, const World& b) {
  const mjModel *m = a.physics()->model(), *n = b.physics()->model();
  if (m->nbody != n->nbody || m->ngeom != n->ngeom || m->nq != n->nq || m->npair != n->npair) return false;
  const auto same = [](const mjtNum* x, const mjtNum* y, int count) {
    for (int i = 0; i < count; ++i) if (std::abs(x[i] - y[i]) > 1e-9) return false;
    return true;
  };
  return same(m->geom_pos, n->geom_pos, 3 * m->ngeom) && same(m->geom_size, n->geom_size, 3 * m->ngeom) && same(m->geom_friction, n->geom_friction, 3 * m->ngeom) &&
         same(m->body_mass, n->body_mass, m->nbody) && same(m->pair_friction, n->pair_friction, 5 * m->npair);
}

}  // namespace

SRF_TEST(config_world_comes_back_from_its_file) {
  const Folder folder;
  for (const std::string name : {"blue-maze", "blue-maze-2"}) {
    const WorldConfig read = WorldConfig::load(kWorlds + name + ".yaml", kPaths);
    World world(read, make_robot);
    for (int i = 0; i < 100; ++i) world.step(0.01);
    const std::string full = (folder.path / (name + "-full.yaml")).string(), changes = (folder.path / (name + "-changes.yaml")).string();
    world.config().save(full, kPaths);
    world.config().save_changes(changes, kPaths);
    std::ifstream saved(changes);
    CHECK_EQ("extends: package://srf_simulator/worlds/" + name + ".yaml\n", std::string(std::istreambuf_iterator<char>(saved), {}));  // 안 고쳤으면 한 줄
    for (const auto& path : {full, changes}) {
      const WorldConfig again = WorldConfig::load(path, kPaths);
      CHECK_EQ(again.to_json(full, kPaths).dump(), read.to_json(full, kPaths).dump());
      World second(again, make_robot), first(read, make_robot);
      for (int i = 0; i < 100; ++i) first.step(0.01), second.step(0.01);
      CHECK(same_model(first, second));
      CHECK(first.find("can_1")->pose.x == second.find("can_1")->pose.x && first.find("pak")->pose.x == second.find("pak")->pose.x);
    }
  }
}

// 가져온 모델의 출처 · 라이선스는 물려받고, 저장해도 남는다
SRF_TEST(config_about_is_kept) {
  const Folder folder;
  const std::string base = folder.write("cup.yaml", "body_type: static\nshape: box\nsize: [1, 1, 1]\nabout: {source: my scan, license: CC0-1.0}\n");
  const std::string child = folder.write("red_cup.yaml", "extends: ./cup.yaml\nabout: {source: painted}\n");
  const ObjectConfig read = ObjectConfig::load(child, kPaths);
  CHECK_EQ(std::string("painted"), read.about.source);
  CHECK_EQ(std::string("CC0-1.0"), read.about.license);
  const std::string full = (folder.path / "full.yaml").string(), changes = (folder.path / "changes.yaml").string();
  read.save(full, kPaths);
  read.save_changes(changes, base, kPaths);
  CHECK(ObjectConfig::load(full, kPaths).about == read.about && ObjectConfig::load(changes, kPaths).about == read.about);
  std::ifstream saved(changes);
  const std::string text(std::istreambuf_iterator<char>(saved), {});
  CHECK(text.find("painted") != std::string::npos && text.find("CC0") == std::string::npos);  // 다른 칸만
}

SRF_TEST(config_save_keeps_what_moved) {
  const Folder folder;
  World world(WorldConfig::load(kWorlds + "blue-maze.yaml", kPaths), make_robot);
  world.step(0.01);
  WorldConfig edited = world.config();
  for (auto& object : edited.objects) if (object.name == "can_1") object.pose.x = 2.4, object.physics.friction = 0.35;
  std::erase_if(edited.objects, [](const auto& object) { return object.name == "inner_1"; });
  CHECK(world.apply(edited));  // 하나 치웠다
  for (int i = 0; i < 50; ++i) world.step(0.01);
  const std::string path = (folder.path / "moved.yaml").string();
  world.config().save_changes(path, kPaths);
  const WorldConfig again = WorldConfig::load(path, kPaths);
  CHECK_EQ(again.objects.size(), edited.objects.size());
  const World second(again, make_robot);
  CHECK(second.find("inner_1") == nullptr);
  const auto can = dynamic_cast<const Solid*>(second.find("can_1"))->config();
  CHECK(std::abs(can.pose.x - 2.4) < 1e-3 && can.physics.friction == 0.35);
}

SRF_TEST(config_physics_file_covers_and_says_so) {
  const Folder folder;
  WorldConfig world = WorldConfig::load(kWorlds + "blue-maze-2.yaml", kPaths);
  const auto notes = world.apply(PhysicsConfig::load(folder.write("pak.yaml", "objects:\n  coca_cola_can: {friction: 0.4, mass: 0.02}\n  can_1: {friction: 0.3}\n  nothing: {friction: 0.1}\n"), kPaths));
  for (const auto& object : world.objects) {
    if (object.name == "can_1") CHECK(object.physics.friction == 0.3 && object.physics.mass == 0.02);  // 가까운 이름이 이긴다
    if (object.name == "can_2") CHECK(object.physics.friction == 0.4);                                    // 찌그러진 캔도 coca_cola_can 을 물려받는다
  }
  const auto said = [&](const std::string& words) { return std::any_of(notes.begin(), notes.end(), [&](const auto& note) { return note.find(words) != std::string::npos; }); };
  CHECK(said("can_1.mass 0.013 (coca_cola_can.yaml) → 0.02 (pak.yaml)"));
  CHECK(said("objects.nothing"));
}

SRF_TEST(config_dials_do_not_rebuild_the_model) {
  World world(WorldConfig::load(kWorlds + "blue-maze.yaml", kPaths), make_robot);
  world.step(0.01);
  const mjModel* model = world.physics()->model();
  WorldConfig edited = world.config();
  for (auto& object : edited.objects) if (object.name == "can_1") object.physics.friction = 0.2, object.physics.mass = 0.05, object.physics.restitution = 0.3;
  CHECK(!world.apply(edited));
  world.step(0.01);
  CHECK(world.physics()->model() == model);
  World fresh(world.config(), make_robot);  // 다이얼로 돌린 것 = 그 값으로 새로 만든 것
  fresh.step(0.01);
  CHECK(same_model(fresh, world));
}

// 도는 중에 모양 · body_type 을 바꾸고 더하고 뺀 월드 = 그 설정으로 새로 만든 월드
SRF_TEST(config_rebuild_equals_a_fresh_world) {
  World world(WorldConfig::load(kWorlds + "blue-maze.yaml", kPaths), make_robot);
  world.step(0.01);
  const auto change = [&](auto edit) {
    WorldConfig next = world.config();
    edit(next.objects);
    CHECK(world.apply(next));
    world.step(0.01);
    World fresh(world.config(), make_robot);
    fresh.step(0.01);
    const auto sorted = [](const World& w, const mjtNum* values, int count) {  // 붙은 차례가 다를 수 있다
      (void)w;
      std::vector<double> out(values, values + count);
      std::sort(out.begin(), out.end());
      return out;
    };
    const mjModel *a = world.physics()->model(), *b = fresh.physics()->model();
    CHECK_EQ(b->nbody, a->nbody);
    CHECK_EQ(b->ngeom, a->ngeom);
    CHECK_EQ(b->npair, a->npair);
    if (a->nbody != b->nbody || a->ngeom != b->ngeom) return;
    const auto mass = sorted(world, a->body_mass, a->nbody), mass_new = sorted(fresh, b->body_mass, b->nbody);
    const auto size = sorted(world, a->geom_size, 3 * a->ngeom), size_new = sorted(fresh, b->geom_size, 3 * b->ngeom);
    for (std::size_t i = 0; i < mass.size(); ++i) CHECK_NEAR(mass_new[i], mass[i], 1e-9);
    for (std::size_t i = 0; i < size.size(); ++i) CHECK_NEAR(size_new[i], size[i], 1e-9);
  };
  const auto at = [](auto& objects, const std::string& name) -> ObjectConfig& { return *std::find_if(objects.begin(), objects.end(), [&](const auto& o) { return o.name == name; }); };
  change([&](auto& objects) { at(objects, "inner_1").parts.front().second.a = 0.8; });
  change([&](auto& objects) { at(objects, "inner_1").body_type = BodyType::Dynamic, at(objects, "inner_1").physics.mass = 2.0; });
  change([&](auto& objects) { at(objects, "inner_1").body_type = BodyType::Static, at(objects, "inner_1").physics.mass.reset(); });
  change([&](auto& objects) { objects.push_back(at(objects, "can_1")), objects.back().name = "can_9", objects.back().pose.x = 3.0; });
  change([&](auto& objects) { std::erase_if(objects, [](const auto& o) { return o.name == "can_1"; }); });
}

// 앱의 자기 패키지 (app.yaml 의 packages): 물건 파일과 그 안의 mesh · texture · urdf 를 읽고, 저장한 글에도 그 이름으로 남는다
SRF_TEST(config_reads_and_saves_the_package_of_an_app) {
  const Folder app, elsewhere;
  const std::string data = kPaths.packages.at("srf_simulator");
  for (const char* sub : {"objects", "meshes", "textures", "urdf"}) fs::create_directories(app.path / sub);
  fs::copy_file(data + "/textures/parquet.jpg", app.path / "textures/wood.jpg");
  fs::copy_file(data + "/objects/two_drawers.urdf", app.path / "urdf/drawers.urdf");
  app.write("meshes/wedge.obj", "v 0 0 0\nv 0.2 0 0\nv 0 0.2 0\nv 0 0 0.2\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n");
  app.write("objects/wedge.yaml", "body_type: static\nshape: mesh\nmesh: package://mine/meshes/wedge.obj\ntexture: ../textures/wood.jpg\n");
  app.write("objects/drawers.yaml", "urdf: package://mine/urdf/drawers.urdf\nbody_type: static\n");
  const Paths paths = with_simulator_package({{{"mine", app.path.string()}}});
  const std::string file = elsewhere.write("w.yaml", "objects:\n  wedge: {extends: package://mine/objects/wedge.yaml}\n  drawers: {extends: package://mine/objects/drawers.yaml, pose: {x: 2}}\n");
  World world(WorldConfig::load(file, paths), make_robot);
  world.step(0.002);
  const std::string saved = (elsewhere.path / "saved.yaml").string(), whole = (elsewhere.path / "wedge.yaml").string();
  world.config().save(saved, paths);
  ObjectConfig::load((app.path / "objects/wedge.yaml").string(), paths).save(whole, paths);
  const auto text = [](const std::string& path) { std::ifstream in(path); return std::string(std::istreambuf_iterator<char>(in), {}); };
  for (const char* uri : {"package://mine/objects/wedge.yaml", "package://mine/objects/drawers.yaml"}) CHECK(text(saved).find(uri) != std::string::npos);
  for (const char* uri : {"package://mine/meshes/wedge.obj", "package://mine/textures/wood.jpg"}) CHECK(text(whole).find(uri) != std::string::npos);
  for (const auto& path : {saved, whole}) CHECK(text(path).find(app.path.string()) == std::string::npos);  // 이 PC 의 경로가 안 남는다
  World again(WorldConfig::load(saved, paths), make_robot);
  again.step(0.002);
  CHECK(same_model(world, again));
}

// package:// 는 표가 먼저, 그다음 URDF 의 패키지와 라이브러리가 주는 로봇. 그 밖의 이름은 짐작하지 않고 말하고 멈춘다
SRF_TEST(urdf_packages_come_from_the_table) {
  const std::string dir = "/apps/my_robot/urdf", wheel = "package://turtlebot3_description/meshes/wheel.stl";
  CHECK_EQ(std::string("/apps/my_robot/meshes/a.stl"), robots::resolve_package_path(dir, "package://my_robot/meshes/a.stl"));
  CHECK_EQ(robots::robots_directory() + "/robotis/turtlebot3_description/meshes/wheel.stl", robots::resolve_package_path(dir, wheel));
  CHECK_EQ(std::string("/mine/meshes/wheel.stl"), robots::resolve_package_path(dir, wheel, {{"turtlebot3_description", "/mine"}}));
  CHECK_EQ(std::string("/apps/my_robot/urdf/a.stl"), robots::resolve_package_path(dir, "a.stl"));
  CHECK_EQ(std::string("<!-- package://a and package://b: stock --><mesh filename=\"/mine/a.stl\"/>"), robots::resolve_packages("<!-- package://a and package://b: stock --><mesh filename=\"package://m/a.stl\"/>", dir, {{"m", "/mine"}}));
  std::string why;
  try {
    (void)robots::resolve_package_path(dir, "package://their_robot/a.stl", {{"mine", "/mine"}});
  } catch (const std::runtime_error& error) {
    why = error.what();
  }
  CHECK(why.find("their_robot") != std::string::npos && why.find("known: my_robot, mine") != std::string::npos && why.find("app.yaml") != std::string::npos);
}

SRF_TEST(config_mistakes_stop_with_their_place) {
  CHECK(refuses("objects:\n  a: {body_type: static, shape: box, size: [1, 1, 1], color: [255, 0, 0]}\n", "from 0 to 1"));
  const std::string can = "extends: package://srf_simulator/objects/coca_cola_can.yaml";
  CHECK(refuses("objects:\n  a: {shape: box, size: [1, 1, 1]}\n", "body_type"));
  CHECK(refuses("objects:\n  a: {body_type: dynamic, shape: box, size: [1, 1, 1]}\n", "mass"));
  CHECK(refuses("objects:\n  a: {body_type: dynamic, mass: 0, shape: box, size: [1, 1, 1]}\n", "mass"));
  CHECK(refuses("objects:\n  a: {body_type: static, mass: 1, shape: box, size: [1, 1, 1]}\n", "mass"));
  CHECK(refuses("objects:\n  a: {body_type: kinematic, shape: box, size: [1, 1, 1]}\n", "kinematic"));
  CHECK(refuses("objects:\n  a/b: {" + can + "}\n", "/"));
  CHECK(refuses("objects:\n  a: {" + can + ", frction: 0.3}\n", "frction"));
  CHECK(refuses("objects:\n  a: {extends: package://nowhere/a.yaml}\n", "w.yaml:2: unknown package: package://nowhere/a.yaml (known: srf_simulator)"));
  CHECK(refuses("objects:\n  a: {" + can + ", friction: -1}\n", "friction"));
  CHECK(refuses("objects:\n  a: {body_type: static, shape: mesh, mesh: /tmp/a.obj}\n", "mesh"));
}

SRF_TEST(config_tree_places_moves_and_saves) {
  const Folder folder;
  World world(WorldConfig::load(kWorlds + "cabinet.yaml", kPaths));
  for (int i = 0; i < 100; ++i) world.step(0.01);
  const auto find = [&](const std::string& name) { return dynamic_cast<Solid*>(world.find(name)); };
  CHECK(find("cabinet_1/top_drawer/can") != nullptr && find("cabinet_2/top_drawer") != nullptr);
  CHECK(find("cabinet_2/middle_drawer") == nullptr);  // null 로 뺐다
  // 돌려 놓은 서랍장의 서랍: 앞 (서랍장의 +x) 으로 0.01 + 0.25
  const Solid* drawer = find("cabinet_1/top_drawer");
  CHECK_NEAR(0.26 * std::cos(-1.2), drawer->pose.x, 1e-3);
  CHECK_NEAR(0.26 * std::sin(-1.2), drawer->pose.y, 1e-3);
  CHECK_NEAR(0.52, drawer->z, 1e-3);
  const auto* can = find("cabinet_1/top_drawer/can");
  CHECK(can->z > 0.52 && can->z < 0.54);  // 서랍 바닥에 서 있다

  // 저장 → 읽기: 안 고친 것은 한 줄, 고친 것은 그 칸만
  const std::string path = (folder.path / "a.yaml").string();
  world.config().save_changes(path, kPaths);
  std::ifstream saved(path);
  CHECK_EQ(std::string("extends: package://srf_simulator/worlds/cabinet.yaml\n"), std::string(std::istreambuf_iterator<char>(saved), {}));

  // 문을 밀면 끝에서 멈추고 (서랍장 몸과는 부딪히지 않는다), 서랍은 0.3 m 에서 멈춘다. 저장하면 열린 만큼이 적힌다
  Physics& physics = *world.physics();
  const auto push = [&](const std::string& joint, double force) {
    const int id = physics.joint(joint);
    CHECK(id >= 0);
    for (int i = 0; i < 300; ++i) physics.data()->qfrc_applied[physics.model()->jnt_dofadr[id]] = force, world.step(0.01);
    physics.data()->qfrc_applied[physics.model()->jnt_dofadr[id]] = 0.0;
    return physics.data()->qpos[physics.model()->jnt_qposadr[id]];
  };
  CHECK_NEAR(0.3, push("cabinet_2/top_drawer/joint", 5.0), 0.01);
  CHECK_NEAR(0.0, push("cabinet_2/top_drawer/joint", -5.0), 0.01);
  CHECK_NEAR(0.0, push("cabinet_2/top_drawer/joint", 0.5), 0.01);  // 마찰 (1 N) 보다 약하면 안 열린다
  CHECK_NEAR(1.9, push("cabinet_2/door/joint", 1.0), 0.02);

  // 부모를 옮기면 안의 것이 모두 같이 간다 (열린 만큼도 그대로)
  WorldConfig next = world.config();
  for (auto& object : next.objects) if (object.name == "cabinet_1") object.pose.x = 2.0;
  const double before = drawer->pose.x;
  world.apply(next);
  for (int i = 0; i < 50; ++i) world.step(0.01);
  CHECK_NEAR(before + 2.0, drawer->pose.x, 2e-3);
  CHECK(std::hypot(can->pose.x - drawer->pose.x, can->pose.y - drawer->pose.y) < 0.15 && can->z > 0.52);

  const std::string moved = (folder.path / "moved.yaml").string();
  world.config().save_changes(moved, kPaths);
  World second(WorldConfig::load(moved, kPaths));
  second.step(0.002);
  for (const auto& object : world.objects()) {
    const auto* other = second.find(object->name);
    CHECK(other != nullptr);
    if (other != nullptr) CHECK(std::hypot(object->pose.x - other->pose.x, object->pose.y - other->pose.y, object->z - other->z) < 5e-3);
  }
}

SRF_TEST(config_scale_reaches_everything_inside) {
  const Folder folder;
  const std::string text = R"(objects:
  one: {extends: package://srf_simulator/objects/barrel.yaml, scale: 2, pose: {x: 5}}
  rack:
    body_type: static
    scale: 2
    pose: {x: 1}
    parts: {post: {shape: box, size: [0.2, 0.2, 1.0], pose: {x: 0.3}}, knob: {shape: sphere, radius: 0.1, scale: 1.5, pose: {z: 1}}}
    objects:
      tray:
        body_type: dynamic
        mass: 3
        scale: 0.5
        pose: {z: 0.4}
        shape: box
        size: [0.3, 0.3, 0.1]
        joint: {type: prismatic, axis: [1, 0, 0], limit: {lower: 0, upper: 0.3}, position: 0.1}
)";
  const std::string path = folder.write("w.yaml", text);
  const WorldConfig config = WorldConfig::load(path, kPaths);
  const ObjectConfig plain = ObjectConfig::load("package://srf_simulator/objects/barrel.yaml", kPaths);
  const ObjectConfig &one = config.objects[0], &rack = config.objects[1], &tray = rack.objects[0];
  CHECK_NEAR(5.0, one.pose.x, 1e-12);  // 제 자리는 그대로
  for (std::size_t i = 0; i < plain.parts.size(); ++i) {
    CHECK_NEAR(2.0 * plain.parts[i].second.height, one.parts[i].second.height, 1e-9);
    CHECK_NEAR(2.0 * plain.parts[i].second.z0, one.parts[i].second.z0, 1e-9);
    if (plain.parts[i].second.mesh) CHECK_NEAR(2.0 * plain.parts[i].second.mesh->positions[0][2], one.parts[i].second.mesh->positions[0][2], 1e-5);
  }
  CHECK_NEAR(plain.physics.mass.value_or(0.0), one.physics.mass.value_or(0.0), 1e-12);  // 무게는 적힌 그대로
  CHECK_NEAR(0.6, rack.parts[0].second.x, 1e-9);
  CHECK_NEAR(0.3, rack.parts[1].second.a, 1e-9);     // 0.1 × 1.5 × 2
  CHECK_NEAR(0.8, tray.pose.z, 1e-9);                // 부모의 배율
  CHECK_NEAR(0.15, tray.parts[0].second.a, 1e-9);    // 0.15 × 0.5 × 2
  CHECK_NEAR(0.6, *tray.joint->upper, 1e-9);         // 미는 거리는 자리처럼 부모의 배율
  CHECK_NEAR(0.2, tray.joint->position, 1e-9);

  // 저장하면 적은 길이 그대로다 (곱한 값이 아니라). 옮기면 부모의 배율로 나눈 자리가 적힌다
  World world(config);
  world.config().save(path, kPaths);
  std::ifstream saved(path);
  const std::string kept(std::istreambuf_iterator<char>(saved), {});
  for (const char* line : {"barrel.yaml, scale: 2, pose: {x: 5", "size: [0.2, 0.2, 1.0], pose: {x: 0.3", "radius: 0.1, scale: 1.5, pose: {z: 1", "scale: 0.5\n        pose: {z: 0.4", "size: [0.3, 0.3, 0.1]\n", "limit: {lower: 0, upper: 0.3}, position: 0.1}"})
    CHECK(kept.find(line) != std::string::npos);
  World second(WorldConfig::load(path, kPaths));
  world.step(0.002), second.step(0.002);
  CHECK(same_model(world, second));
  WorldConfig next = world.config();
  next.objects[1].objects[0].pose.z = 1.0;
  next.save(path, kPaths);
  const auto again = srf_engine::yaml::load(path, kPaths);
  CHECK_NEAR(0.5, again["objects"]["rack"]["objects"]["tray"]["pose"]["z"].as_double(), 1e-9);
  CHECK_NEAR(2.0, again["objects"]["one"]["scale"].as_double(), 1e-12);

  // 도는 중에 바꾸면 모양을 다시 만든다
  next = world.config();
  next.objects[0] = [&] { auto file = WorldConfig::load(folder.write("v.yaml", "objects: {one: {extends: package://srf_simulator/objects/barrel.yaml, scale: 3, pose: {x: 5}}}"), kPaths); return file.objects[0]; }();
  CHECK(world.apply(next));

  // 제공하는 물건 모두: 배율을 걸고 저장하면 scale 말고는 배율 없이 저장한 것과 같다
  for (const auto& entry : fs::directory_iterator(kPaths.packages.at("srf_simulator") + "/objects")) {
    if (entry.path().extension() != ".yaml") continue;
    const auto written = [&](const std::string& scale) {
      return WorldConfig::load(folder.write("one.yaml", "objects: {a: {extends: package://srf_simulator/objects/" + entry.path().filename().string() + scale + "}}"), kPaths).objects[0].to_json(path, kPaths);
    };
    srf_engine::Json expected = srf_engine::Json::object();
    try {
      if (!ObjectConfig::load(entry.path().string(), kPaths).urdf.empty()) continue;
      expected = written("");
    } catch (const std::runtime_error&) {
      continue;  // 월드에 혼자 못 서는 것 (서랍)
    }
    srf_engine::Json rest = srf_engine::Json::object();
    const srf_engine::Json got = written(", scale: 0.37");
    for (const auto& [key, value] : got.as_object()) if (key != "scale") rest[key] = value;
    CHECK(got.contains("scale"));
    CHECK_EQ(expected.dump(), rest.dump());
  }

  CHECK(refuses("objects: {a: {extends: package://srf_simulator/objects/barrel.yaml, scale: 0}}", "scale"));
  CHECK(refuses("robots: {a: {extends: package://srf_simulator/robots/drone.yaml, scale: 2}}", "urdf"));
}

SRF_TEST(config_save_writes_a_value_put_back) {  // 밑 파일이 덮은 값을 물건 파일의 값으로 되돌려도 값으로 적힌다 (null 이 아니라)
  const Folder folder;
  const std::string base = folder.write("base.yaml", "objects:\n  a: {extends: package://srf_simulator/objects/coca_cola_can.yaml, mass: 0.02}\n");
  World world(WorldConfig::load(base, kPaths));
  WorldConfig next = world.config();
  next.objects.front().physics.mass = 0.013;
  world.apply(next);
  const std::string path = (folder.path / "back.yaml").string();
  world.config().save_changes(path, kPaths);
  CHECK(WorldConfig::load(path, kPaths).objects.front().physics.mass == 0.013);
}

// 고정 묶음 (몸 – fixed 칸) 에 단 서랍은 그 묶음의 어느 것과도 안 부딪히고, 묶음 밖의 고정 물건과는 부딪힌다
SRF_TEST(config_fastened_objects_are_one_body) {
  const Folder folder;
  const auto open = [&](const std::string& stop_joint) {
    World world(WorldConfig::load(folder.write("w.yaml", R"(objects:
  body:
    body_type: static
    shape: box
    size: [0.1, 0.1, 0.1]
    objects:
      stop: {body_type: static, shape: box, size: [0.1, 0.1, 0.1], pose: {x: 0.3})" + stop_joint + R"(}
      shelf:
        body_type: static
        joint: {type: fixed}
        shape: box
        size: [0.1, 0.1, 0.02]
        pose: {z: 0.2}
        objects:
          slider: {body_type: dynamic, mass: 1, shape: box, size: [0.1, 0.08, 0.08], pose: {x: 0.05, z: -0.19}, joint: {type: prismatic, limit: {lower: 0, upper: 0.5}}}
)"), kPaths));
    world.step(0.01);
    Physics& physics = *world.physics();
    const int id = physics.joint("body/shelf/slider/joint");
    for (int i = 0; i < 200; ++i) physics.data()->qfrc_applied[physics.model()->jnt_dofadr[id]] = 3.0, world.step(0.01);
    return physics.data()->qpos[physics.model()->jnt_qposadr[id]];
  };
  CHECK_NEAR(0.5, open(", joint: {type: fixed}"), 0.01);  // stop 도 같은 묶음: 지나간다
  CHECK_NEAR(0.15, open(""), 0.02);                       // 안 붙은 고정 물건: 걸린다
}

SRF_TEST(config_joint_rules_stop) {
  const auto inside = [](const std::string& parent, const std::string& child) {
    return "objects:\n  p:\n    " + parent + "\n    shape: box\n    size: [1, 1, 1]\n    objects:\n      c: {shape: box, size: [1, 1, 1], " + child + "}\n";
  };
  const std::string still = "body_type: static", moving = "body_type: dynamic\n    mass: 1";
  CHECK(refuses(inside(moving, "body_type: static"), "write dynamic and mass"));
  CHECK(refuses(inside(moving, "body_type: static, joint: {type: fixed}"), "dynamic"));
  CHECK(refuses(inside(still, "body_type: dynamic, mass: 1, joint: {type: fixed}"), "static"));
  CHECK(refuses(inside(still, "body_type: static, joint: {type: continuous}"), "dynamic"));
  CHECK(refuses(inside(still, "body_type: dynamic, mass: 1, joint: {type: revolute}"), "limit"));
  CHECK(refuses("objects:\n  a: {extends: package://srf_simulator/objects/drawer_cabinet.yaml, objects: {top_drawr: null}}\n", "top_drawr"));
  CHECK(refuses("objects:\n  a: {body_type: static, shape: box, size: [1, 1, 1], joint: {type: fixed}}\n", "has no parent"));
}

SRF_TEST(config_urdf_object_reads_links_and_covers_them) {
  const Folder folder;
  const std::string drawers = "extends: package://srf_simulator/objects/two_drawers.yaml";
  World world(WorldConfig::load(folder.write("w.yaml", "objects:\n  a: {" + drawers + ", pose: {x: 1.0, yaw: 1.5708}, objects: {drawer_1: {mass: 2.5, joint: {position: 0.2, friction: 4.0}}}}\n"), kPaths));
  world.step(0.01);
  Physics& physics = *world.physics();
  const auto open = [&](const std::string& joint) { return physics.data()->qpos[physics.model()->jnt_qposadr[physics.joint("a/" + joint)]]; };
  CHECK_NEAR(2.5, physics.model()->body_mass[physics.body("a/drawer_1")], 1e-9);
  CHECK_NEAR(1.0, physics.model()->body_mass[physics.body("a/drawer_2")], 1e-9);
  CHECK_NEAR(0.2, open("shelf_to_drawer_1"), 1e-3);
  CHECK_NEAR(0.21, physics.body_pose(physics.body("a/drawer_1")).y, 1e-3);  // 돌려 놓은 앞쪽으로 0.01 + 0.2
  const auto pull = [&](const std::string& joint, double force) {
    for (int i = 0; i < 300; ++i) physics.data()->qfrc_applied[physics.model()->jnt_dofadr[physics.joint("a/" + joint)]] = force, world.step(0.01);
    physics.data()->qfrc_applied[physics.model()->jnt_dofadr[physics.joint("a/" + joint)]] = 0.0;
    return open(joint);
  };
  CHECK_NEAR(0.2, pull("shelf_to_drawer_1", 3.0), 0.01);  // 덮은 마찰 4 N
  CHECK_NEAR(0.3, pull("shelf_to_drawer_2", 3.0), 0.01);  // URDF 의 1 N. frame (shelf 에 fixed) 의 상자 속에서도 안 부딪힌다
  const std::string path = (folder.path / "b.yaml").string();
  world.config().save_changes(path, kPaths);
  World second(WorldConfig::load(path, kPaths));
  second.step(0.01);
  CHECK_NEAR(0.3, second.physics()->data()->qpos[second.physics()->model()->jnt_qposadr[second.physics()->joint("a/shelf_to_drawer_2")]], 2e-3);
  CHECK(refuses("objects:\n  a: {" + drawers + ", objects: {drawr_1: {mass: 1}}}\n", "drawr_1"));
  CHECK(refuses("objects:\n  a: {" + drawers + ", objects: {drawer_1: {joint: {motor: {gain: 3}}}}}\n", "only in a robot"));
  CHECK(refuses("objects:\n  a: {" + drawers + ", objects: {shelf: {joint: {friction: 3}}}}\n", "no moving joint"));
}

// 로봇의 URDF 를 고치지 않고 두 길 (로봇 · 그냥 물건) 로 읽어도 link · 무게 · 관절이 같다. link 에 덮은 값은 로봇에도 먹는다
SRF_TEST(config_robot_urdf_is_an_object_too) {
  const Folder folder;
  const std::string robot = "robots:\n  pak: {extends: package://srf_simulator/robots/turtlebot3_manipulation.yaml";
  World plain(WorldConfig::load(folder.write("a.yaml", "objects:\n  model: {urdf: package://srf_simulator/robots/robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf}\n"), kPaths));
  World driven(WorldConfig::load(folder.write("b.yaml", robot + "}\n"), kPaths), make_robot);
  plain.step(0.01), driven.step(0.01);
  const mjModel *a = plain.physics()->model(), *b = driven.physics()->model();
  CHECK_EQ(b->nbody, a->nbody);
  CHECK_EQ(b->njnt, a->njnt);
  CHECK_EQ(0, a->nu);
  for (int i = 1; i < b->nbody; ++i) {
    const int same = plain.physics()->body(std::string("model/") + mj_id2name(b, mjOBJ_BODY, i));
    CHECK(same >= 0);
    if (same >= 0) CHECK_NEAR(b->body_mass[i], a->body_mass[same], 1e-9);
  }
  World tuned(WorldConfig::load(folder.write("c.yaml", robot + ", objects: {base_link: {mass: 2.0}, wheel_left_link: {friction: 0.7, joint: {damping: 0.03}}, link3: {joint: {motor: {gain: 25, max_force: 3.5}}}}}\n"), kPaths), make_robot);
  tuned.step(0.01);
  const Physics& p = *tuned.physics();
  const mjModel* m = p.model();
  CHECK_NEAR(2.0, m->body_mass[p.body("base_link")], 1e-9);
  CHECK_NEAR(0.7, m->geom_friction[3 * m->body_geomadr[p.body("wheel_left_link")]], 1e-9);
  CHECK_NEAR(0.03, m->dof_damping[m->jnt_dofadr[p.joint("wheel_left_joint")]], 1e-9);
  CHECK_NEAR(25.0, m->actuator_gainprm[mjNGAIN * p.actuator("joint2")], 1e-9);  // link3 을 움직이는 것은 joint2
  CHECK_NEAR(3.5, m->actuator_forcerange[2 * p.actuator("joint2") + 1], 1e-9);

  WorldConfig physics = WorldConfig::load(folder.write("d.yaml", robot + "}\n"), kPaths);  // 트윈의 물성 파일: 월드 이름 없이 로봇 파일 이름으로
  const std::string dials = folder.write("twin.yaml", "robots:\n  turtlebot3_manipulation: {objects: {base_link: {mass: 1.9}}, command_delay: 0.03}\n  other: {objects: {base_link: {mass: 1}}}\n");
  const PhysicsConfig given = PhysicsConfig::load(dials, kPaths);
  const auto notes = physics.apply(given);
  const auto said = [&](const std::string& words) { return std::any_of(notes.begin(), notes.end(), [&](const auto& note) { return note.find(words) != std::string::npos; }); };
  CHECK(said("pak/base_link.mass (urdf) → 1.9 (twin.yaml)") && said("robots.other"));
  CHECK(physics.robots.front().object.links.at("base_link").mass == 1.9 && physics.robots.front().physics.command_delay == 0.03);
  given.save(dials);
  const PhysicsConfig same = PhysicsConfig::load(dials, kPaths);
  CHECK(same.robots == given.robots && same.robot_links == given.robot_links);
}

SRF_TEST(config_a_robot_is_one_file_under_robots) {
  const std::string file = "package://srf_simulator/robots/turtlebot3_manipulation.yaml", pak = "robots:\n  pak: {extends: " + file;
  const std::string urdf = "robots:\n  pak: {urdf: package://srf_simulator/robots/robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf";
  CHECK(refuses("robots:\n  pak: {drive: {left: {link: wheel_left_link}}}\n", "robots.pak.urdf"));
  CHECK(refuses(urdf + "}\n", "needs drive, arm, legs or fly"));
  CHECK(refuses("objects:\n  pak: {extends: " + file + "}\n", "write pak under robots"));
  CHECK(refuses("objects:\n  pak: {extends: package://srf_simulator/objects/box.yaml}\n" + pak + "}\n", "already has the name pak"));
  CHECK(refuses(pak + ", object: robot1}\n", "object"));
  CHECK(refuses(pak + ", lidar: {link: scan}}\n", "scan"));
  CHECK(refuses(pak + ", arm: {joints: {joint9: {gain: 1, speed_gain: 0, max_force: 1}}}}\n", "joint9"));
  CHECK(refuses(pak + ", drive: {wheel_radius: 0}}\n", "wheel_radius"));
  CHECK(refuses(urdf + ", drive: {left: {link: wheel_lft_link}}}\n", "wheel_lft_link"));
}

// 배치 (one_of) 는 로봇의 자리만 바꾼다. 물성을 덮어도, 저장했다 다시 읽어도 그 자리다
SRF_TEST(config_a_layout_moves_a_robot_and_nothing_else) {
  const Folder folder;
  const std::string base = "robots:\n  pak: {extends: package://srf_simulator/robots/turtlebot3_waffle_pi.yaml, pose: {x: 1}}\none_of:\n  far: {robots: ";
  WorldConfig config = WorldConfig::load(folder.write("w.yaml", base + "{pak: {pose: {x: 3}}}}\n"), kPaths);
  PhysicsConfig physics;
  physics.robots["pak"].command_delay = 0.05;
  (void)config.apply(physics);
  const std::string path = (folder.path / "saved.yaml").string();
  config.save(path, kPaths);
  const WorldConfig again = WorldConfig::load(path, kPaths);
  for (const WorldConfig* one : {static_cast<const WorldConfig*>(&config), &again}) {
    CHECK_NEAR(1.0, one->robots.at(0).object.pose.x, 1e-12);
    CHECK_NEAR(3.0, one->one_of.at(0).robots.at(0).object.pose.x, 1e-12);
    CHECK(one->one_of.at(0).robots.at(0).physics.command_delay == 0.05);
  }
  CHECK(refuses(base + "{pak: null}}\n", "same in every layout"));
  CHECK(refuses(base + "{other: {pose: {x: 1}}}}\n", "same in every layout"));
  CHECK(refuses(base + "{pak: {status_delay: 0.1}}}\n", "status_delay"));
}

// 저장은 연 글에서 시작한다: 다른 이름으로도 주석이 가고, 덮이는 파일의 옛 주석은 새 값 옆에 안 남는다
SRF_TEST(config_saving_starts_from_the_opened_text) {
  const Folder folder;
  const std::string head = "gravity: 9.81\n# 옮긴 까닭\nobjects: {box: {extends: package://srf_simulator/objects/box.yaml, pose: {x: ";
  const std::string path = folder.write("mine.yaml", head + "1, y: 0}}}   # 창가\n"), other = folder.write("other.yaml", "gravity: 1.62   # 달\n");
  const auto text = [](const std::string& file) { std::stringstream out; out << std::ifstream(file).rdbuf(); return out.str(); };
  WorldConfig config = WorldConfig::load(path, kPaths);
  config.objects.front().pose.x = 2.5;
  config.save(other, kPaths);
  CHECK_EQ(head + "2.5, y: 0}}}   # 창가\n", text(other));
  CHECK_EQ(head + "1, y: 0}}}   # 창가\n", text(path));
  config.save_changes(other, kPaths);  // 연 파일을 물려받는 새 글
  CHECK_EQ(std::string("extends: ./mine.yaml\nobjects: {box: {pose: {x: 2.5}}}\n"), text(other));
  folder.write("other.yaml", "extends: ./mine.yaml\n# 창가로\nobjects: {box: {pose: {x: 2}}}   # 자\n");
  config.save_changes(other, kPaths);  // 같은 파일을 물려받던 것이면 그 글에서
  CHECK_EQ(std::string("extends: ./mine.yaml\n# 창가로\nobjects: {box: {pose: {x: 2.5}}}   # 자\n"), text(other));
  // 물성 파일: 읽어서 한 값을 바꿔 그 파일에
  const std::string dial = folder.write("pak.yaml", "# 잰 것\nground: {friction: 0.60}   # 비탈\nrobots:\n  pak:\n    command_delay: 0.03   # s\n");
  PhysicsConfig physics = PhysicsConfig::load(dial, kPaths);
  physics.save(dial);
  CHECK_EQ(std::string("# 잰 것\nground: {friction: 0.60}   # 비탈\nrobots:\n  pak:\n    command_delay: 0.03   # s\n"), text(dial));
  physics.robots["pak"].command_delay = 0.045;
  physics.save(dial);
  CHECK_EQ(std::string("# 잰 것\nground: {friction: 0.60}   # 비탈\nrobots:\n  pak:\n    command_delay: 0.045   # s\n"), text(dial));
  // 저장하지 않은 글로 읽기: 디스크는 그대로
  CHECK_NEAR(4.0, WorldConfig::load(path, kPaths, {{path, "objects: {box: {extends: package://srf_simulator/objects/box.yaml, pose: {x: 4}}}\n"}}).objects.front().pose.x, 1e-12);
  CHECK_NEAR(1.0, WorldConfig::load(path, kPaths).objects.front().pose.x, 1e-12);
}

// 읽은 월드를 그 파일에 그대로 저장하면 글자까지 같다 (로봇 파일의 extends 도 남는다: 물성 파일이 그 이름으로 찾는다)
SRF_TEST(config_saving_a_world_unchanged_keeps_its_text) {
  const Folder folder;
  std::stringstream before, after;
  before << std::ifstream(kWorlds + "blue-maze.yaml").rdbuf();
  const std::string same = folder.write("same.yaml", before.str());
  WorldConfig::load(same, kPaths).save(same, kPaths);
  after << std::ifstream(same).rdbuf();
  CHECK_EQ(before.str(), after.str());
  WorldConfig config = WorldConfig::load(kWorlds + "blue-maze.yaml", kPaths);
  config.robots.front().physics.current_ratio = 0.9;
  const std::string path = (folder.path / "tuned.yaml").string();
  config.save(path, kPaths);
  WorldConfig again = WorldConfig::load(path, kPaths);
  CHECK(again.robots.front().physics.current_ratio == 0.9 && again.robots.front().left == config.robots.front().left);
  PhysicsConfig physics;
  physics.robots["turtlebot3_manipulation"].current_ratio = 0.8;
  (void)again.apply(physics);
  CHECK(again.robots.front().physics.current_ratio == 0.8);
}

// 라이브러리의 파일마다: 안 바꾸면 글자까지 같고, 숫자 하나를 바꾸면 그 줄 하나만 다르다
SRF_TEST(config_library_files_change_one_line_at_a_time) {
  int files = 0, numbers = 0;
  for (const auto& entry : std::filesystem::recursive_directory_iterator(kPaths.packages.at("srf_simulator"))) {
    if (entry.path().extension() != ".yaml") continue;
    std::stringstream read;
    read << std::ifstream(entry.path()).rdbuf();
    const std::string text = read.str();
    const srf_engine::Json document = srf_engine::yaml::parse(text);
    CHECK_EQ(text, srf_engine::yaml::update(text, document));
    ++files;
    int leaves = 0;
    const std::function<srf_engine::Json(const srf_engine::Json&, int&)> bump = [&](const srf_engine::Json& node, int& left) -> srf_engine::Json {
      if (node.is_number()) return left-- == 0 ? srf_engine::Json(node.as_double() + 0.125) : node;
      if (node.is_array()) {
        auto out = srf_engine::Json::array();
        for (const auto& item : node.as_array()) out.push(bump(item, left));
        return out;
      }
      if (!node.is_object()) return node;
      auto out = srf_engine::Json::object();
      for (const auto& [key, item] : node.as_object()) out[key] = bump(item, left);
      return out;
    };
    int count = 1 << 30;
    (void)bump(document, count);
    leaves = (1 << 30) - count;
    for (int i = 0; i < leaves; i += 1 + leaves / 8) {  // 파일이 커서 고루 몇 군데만
      int left = i;
      std::istringstream a(text), b(srf_engine::yaml::update(text, bump(document, left)));
      int different = 0;
      std::string x, y;
      while (std::getline(a, x)) {
        CHECK(static_cast<bool>(std::getline(b, y)));
        different += x != y;
      }
      CHECK(!std::getline(b, y));
      CHECK_EQ(1, different);
      ++numbers;
    }
  }
  std::printf("  파일 %d, 숫자 %d\n", files, numbers);
  CHECK(files > 5 && numbers > 50);
}

// 월드의 one_of: seed 가 배치를 고른다. 다른 배치는 원본을 물려받아 고친 칸만 적는다
SRF_TEST(a_world_has_several_layouts_and_its_seed_picks_one) {
  const Folder folder;
  const std::string file = folder.write("w.yaml",
                                        "objects:\n"
                                        "  a: {extends: package://srf_simulator/objects/worker.yaml, pose: {x: 1, y: 2}}\n"
                                        "  b: {extends: package://srf_simulator/objects/barrel.yaml}\n"
                                        "one_of:\n"
                                        "  layout_2: {objects: {a: {pose: {x: 5}}, b: null}}\n"
                                        "  layout_3: {ground: {friction: 0.2}, objects: {c: {extends: package://srf_simulator/objects/stool.yaml, pose: {x: 3}}}}\n");
  WorldConfig config = WorldConfig::load(file, kPaths);
  CHECK(config.one_of.size() == 2);
  const auto at = [&](std::optional<Seed> seed) {
    config.seed = seed;
    return std::make_unique<World>(config);
  };
  CHECK(at({})->find("b") != nullptr && at({})->find("c") == nullptr && at({})->find("a")->pose.x == 1.0);
  const auto second = at(Seed{1}), third = at(Seed{2}), again = at(Seed{4});
  CHECK(second->find("a")->pose.x == 5.0 && second->find("a")->pose.y == 2.0 && second->find("b") == nullptr);
  CHECK(third->find("a")->pose.x == 1.0 && third->find("b") != nullptr && third->find("c") != nullptr);
  CHECK(again->find("a")->pose.x == 5.0);  // 셋으로 나눈 나머지
  CHECK(third->config().ground.friction == 0.2);
  CHECK(!config.one_of[0].objects[0].source.empty());  // 고친 물건도 제 파일을 안다
  // 도는 중에 다른 배치로
  WorldConfig next = config;
  next.seed = Seed{1};
  CHECK(third->apply(next) && third->find("b") == nullptr && third->find("c") == nullptr);
  // 저장하고 다시 읽어도 같다
  config.seed = Seed{1};
  config.save((folder.path / "again.yaml").string(), kPaths);
  const WorldConfig read = WorldConfig::load((folder.path / "again.yaml").string(), kPaths);
  CHECK(read.one_of.size() == 2 && read.one_of[0].objects.size() == 1 && read.one_of[0].objects[0].pose.x == 5.0 && read.one_of[1].objects.size() == 3);
  // 돌던 월드를 고친 것만 저장: 고른 배치 하나만 남는다
  second->config().save_changes((folder.path / "ran.yaml").string(), kPaths);
  const WorldConfig ran = WorldConfig::load((folder.path / "ran.yaml").string(), kPaths);
  CHECK(ran.one_of.empty() && ran.objects.size() == 1 && ran.objects[0].pose.x == 5.0);
  bool refused = false;
  try {
    (void)WorldConfig::load(folder.write("bad.yaml", "objects: {}\none_of: {layout_2: {objects: {nope: null}}}\n"), kPaths);
  } catch (const std::exception& error) {
    refused = std::string(error.what()).find("one_of.layout_2.objects.nope") != std::string::npos;
  }
  CHECK(refused);
}

SRF_TEST(each_shape_of_one_of_can_move_in_its_own_way) {
  const std::string path = "/tmp/srf_test_shape_motion.yaml";
  const auto text = [](int seed) {
    return "objects:\n  a:\n    seed: " + std::to_string(seed) + "\n    body_type: dynamic\n    mass: 1\n    shape: box\n    size: [0.2, 0.2, 0.2]\n"
           "    animation: {duration: 1, fill_mode: forwards, timing_function: linear, keyframes: {to: {x: 1}}}\n"
           "    one_of:\n      up: {animation: {keyframes: {to: {x: null, z: 0.5}}}}\n      still: {animation: null}\n      same: {color: [1, 0, 0]}\n";
  };
  const std::array<std::array<double, 2>, 4> ends{{{1.0, 0.0}, {0.0, 0.5}, {0.0, 0.0}, {1.0, 0.0}}};  // x · z
  for (int seed = 0; seed < 4; ++seed) {
    World world(WorldConfig::load(path, with_simulator_package({}), {{path, text(seed)}}));
    for (int i = 0; i < 150; ++i) world.step(0.01);
    const auto* a = world.find("a");
    CHECK_NEAR(ends[static_cast<std::size_t>(seed)][0], a->pose.x, 0.01);
    CHECK_NEAR(ends[static_cast<std::size_t>(seed)][1], a->z, 0.01);
  }
  const auto read = WorldConfig::load(path, with_simulator_package({}), {{path, text(0)}});  // 적었다 읽어도 같다
  const std::string again = "/tmp/srf_test_shape_motion_again.yaml";
  read.save(again, with_simulator_package({}));
  const auto back = WorldConfig::load(again, with_simulator_package({}));
  CHECK(back.objects[0].animation == read.objects[0].animation);
  for (std::size_t i = 0; i < 3; ++i) CHECK(back.objects[0].one_of[i].animation == read.objects[0].one_of[i].animation);
  CHECK(!back.objects[0].one_of[1].animation);
}

// 키마다의 속도 곡선 (CSS 의 키프레임 안 timing_function): 그 키에서 다음 키까지
SRF_TEST(each_key_of_a_motion_has_its_own_curve) {
  const Folder folder;
  const std::string path = folder.write("w.yaml",
      "objects:\n"
      "  fan:\n    shape: box\n    size: [0.1, 0.1, 1]\n    body_type: static\n"
      "    objects: {blade: {body_type: dynamic, mass: 1, shape: box, size: [0.6, 0.05, 0.02], pose: {z: 1.2}, joint: {type: continuous, axis: [0, 0, 1]}, "
      "animation: {duration: 3, timing_function: linear, fill_mode: forwards, keyframes: {from: {position: 0, timing_function: step-end}, 50%: 1, to: {position: 2}}}}}\n"
      "  box: {body_type: dynamic, mass: 1, shape: box, size: [0.1, 0.1, 0.1], pose: {x: 3}, "
      "animation: {duration: 1, keyframes: {from: {x: 0, timing_function: linear}, 50%: {x: 1, timing_function: 'cubic-bezier(0.34, 1.56, 0.64, 1)'}, to: {x: 2}}}}\n");
  const auto config = WorldConfig::load(path, kPaths);
  const auto& blade = *config.objects[0].objects[0].animation;
  CHECK_NEAR(0.0, blade.value("", 0.0, 0.49), 1e-9);  // 그대로 있다가
  CHECK_NEAR(1.0, blade.value("", 0.0, 0.50), 1e-9);  // 한 번에
  CHECK_NEAR(1.5, blade.value("", 0.0, 0.75), 1e-6);  // 안 적은 키는 전체의 것
  const auto& box = *config.objects[1].animation;
  CHECK_NEAR(0.5, box.value("x", 0.0, 0.25), 1e-6);
  CHECK(box.value("x", 0.0, 0.85) > 2.0);  // 넘었다가 돌아온다
  config.save((folder.path / "back.yaml").string(), kPaths);
  const auto back = WorldConfig::load((folder.path / "back.yaml").string(), kPaths);
  CHECK(*back.objects[0].objects[0].animation == blade && *back.objects[1].animation == box);
  World world(config);  // 건너뛴 걸음이 빠르기로 들어가지 않는다
  double fastest = 0.0;
  for (int i = 0; i < 1000; ++i) {
    world.step(0.002);
    const auto* data = world.physics()->data();
    fastest = std::max(fastest, std::fabs(data->qvel[world.physics()->model()->jnt_dofadr[world.physics()->joint("fan/blade/joint")]]));
  }
  CHECK(fastest < 2.0);
  std::string refused;
  try {
    (void)WorldConfig::load(folder.write("bad.yaml", "objects: {a: {body_type: dynamic, mass: 1, shape: box, size: [1, 1, 1], animation: {keyframes: {to: {x: 1, timing_function: fast}}}}}\n"), kPaths);
  } catch (const std::exception& error) {
    refused = error.what();
  }
  CHECK(refused.find("step-end") != std::string::npos);
}

// 모양마다 안의 물건도 다르다: 원본을 물려받아 고친 것만 (길이 · 관절 · 움직임), 빼고 더한다
SRF_TEST(each_shape_of_one_of_has_its_own_things_inside) {
  const Folder folder;
  (void)folder.write("chest.yaml",
      "body_type: static\nscale: 2\nshape: box\nsize: [0.5, 0.5, 0.5]\n"
      "objects:\n"
      "  drawer: {body_type: dynamic, mass: 1, shape: box, size: [0.4, 0.4, 0.1], pose: {z: 0.6}, joint: {type: prismatic, axis: [1, 0, 0], limit: {lower: 0, upper: 0.3}}, "
      "animation: {duration: 1, fill_mode: forwards, timing_function: linear, keyframes: {to: 0.1}}}\n"
      "  lamp: {shape: box, size: [0.1, 0.1, 0.1], pose: {x: 1}, body_type: static}\n"
      "one_of:\n"
      "  long: {objects: {drawer: {size: [0.8, 0.4, 0.1], joint: {limit: {upper: 0.6}}, animation: {keyframes: {to: 0.5}}}}}\n"
      "  bare: {objects: {lamp: null, drawer: {animation: null}, foot: {shape: box, size: [0.1, 0.1, 0.1], pose: {x: -1}, body_type: static}}}\n"
      "  red: {color: [1, 0, 0]}\n");
  const std::string path = folder.write("w.yaml", "objects:\n  a: {extends: ./chest.yaml}\n");
  const auto slid = [](World& world) {
    for (int i = 0; i < 600; ++i) world.step(0.002);
    return world.physics()->data()->qpos[world.physics()->model()->jnt_qposadr[world.physics()->joint("a/drawer/joint")]];
  };
  const auto check = [&](const std::string& file) {
    for (std::uint32_t seed = 0; seed < 4; ++seed) {
      auto config = WorldConfig::load(file, kPaths);
      config.objects[0].seed = Seed{seed};
      World world(config);
      const double at = slid(world);
      if (seed != 2) CHECK_NEAR(seed == 1 ? 1.0 : 0.2, at, 1e-2);  // 배율 2
      CHECK_NEAR(seed == 1 ? 0.8 : 0.4, dynamic_cast<const Solid*>(world.find("a/drawer"))->config().parts[0].second.a, 1e-9);
      CHECK((world.find("a/lamp") == nullptr) == (seed == 2) && (world.find("a/foot") != nullptr) == (seed == 2));
    }
  };
  check(path);
  // 적었다가 다시 읽어도, 물려받은 파일에서 다른 칸만 적어도 같다
  const auto read = WorldConfig::load(path, kPaths);
  read.save((folder.path / "back.yaml").string(), kPaths);
  check((folder.path / "back.yaml").string());
  read.objects[0].save((folder.path / "whole.yaml").string(), kPaths);
  check(folder.write("w2.yaml", "objects:\n  a: {extends: ./whole.yaml}\n"));
  // 도는 월드에서 모양을 바꾸고, 돌던 것을 적는다
  auto config = read;
  config.objects[0].seed = Seed{1};
  World world(config);
  (void)slid(world);
  config.objects[0].seed = Seed{2};
  (void)world.apply(config);
  CHECK(world.find("a/lamp") == nullptr && world.find("a/foot") != nullptr);
  world.config().save((folder.path / "ran.yaml").string(), kPaths);
  check((folder.path / "ran.yaml").string());
  // 한 모양에서 물건 하나를 빼면 그것만 없어진다
  auto fewer = config;
  std::erase_if(fewer.objects[0].one_of[1].objects, [](const auto& one) { return one.name == "foot"; });
  (void)world.apply(fewer);
  CHECK(world.find("a/foot") == nullptr && world.find("a/drawer") != nullptr);
  // 물려받는 쪽에서 되살리고 되돌린 것도 적힌다
  auto undone = read;
  undone.objects[0].one_of[0].own_objects = false, undone.objects[0].one_of[0].objects.clear();
  undone.save((folder.path / "undone.yaml").string(), kPaths);
  auto same = WorldConfig::load((folder.path / "undone.yaml").string(), kPaths);
  same.objects[0].seed = Seed{1};
  World again(same);
  CHECK_NEAR(0.2, slid(again), 1e-2);
}
