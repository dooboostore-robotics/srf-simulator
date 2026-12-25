// 물건 파일의 generator · seed: 파일마다 만들어지나, 고르는 것이 되풀이되나, 저장 · 도는 중 바꾸기
#include <filesystem>
#include <fstream>
#include <map>
#include <set>

#include "gallery/entry.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

namespace {

using namespace srf_simulator;
namespace fs = std::filesystem;

const Packages kPackages = with_simulator_package({});
const std::string kObjects = "package://srf_simulator/objects/";

struct Folder {
  fs::path path = fs::temp_directory_path() / "srf_simulator_test_generator";
  Folder() { fs::remove_all(path), fs::create_directories(path); }
  ~Folder() { fs::remove_all(path); }
  WorldConfig world(const std::string& yaml, const std::string& name = "w.yaml") const {
    const std::string file = (path / name).string();
    return WorldConfig::load(file, kPackages, {{file, yaml}});
  }
};

// 보이는 모양: 메시의 점과 색을 다 더한 것
double look(const WorldObject& object) {
  std::vector<RobotVisual> visuals;
  object.visuals(visuals);
  double sum = 0.0, weight = 1.0;
  for (const auto& v : visuals) {
    sum += weight * (v.color[0] + 2.0 * v.color[1] + 3.0 * v.color[2] + v.size[0] + v.size[1]);
    if (v.mesh) for (const auto& p : v.mesh->positions) sum += weight * (p[0] + 2.0 * p[1] + 3.0 * p[2]);
    weight += 0.37;
  }
  return sum;
}
std::string error_of(const std::function<void()>& run) {
  try {
    run();
  } catch (const std::exception& error) {
    return error.what();
  }
  return {};
}
bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

}  // namespace

// 갤러리에 있는 것은 (열기구만 빼고) 물건 파일로 놓을 수 있고, 파일이 적은 칸은 표가 아는 칸 전부다
SRF_TEST(generator_every_object_has_a_file) {
  std::vector<gallery::Entry> entries;
  gallery::add_furniture(entries), gallery::add_devices(entries), gallery::add_building(entries), gallery::add_town(entries), gallery::add_items(entries);
  const Generators table = library_generators();
  std::set<std::string> used;
  WorldConfig config;
  double x = 0.0;
  std::size_t count = 0;  // 안의 물건까지
  for (const auto& entry : entries) {
    if (std::string(entry.name) == "hot_air_balloon") continue;
    ObjectConfig object = ObjectConfig::load(kPackages.at("srf_simulator") + "/objects/" + entry.name + ".yaml", kPackages);
    CHECK(object.generator.has_value());
    CHECK_EQ(table.at(object.generator->name).options.as_object().size(), object.generator->options.as_object().size());
    const std::function<void(const ObjectConfig&)> each = [&](const ObjectConfig& made) {
      if (made.generator) used.insert(made.generator->name);
      ++count;
      for (const auto& child : made.objects) each(child);
    };
    each(object);
    object.pose.x = x += 30.0;
    config.objects.push_back(object);
  }
  CHECK_EQ(table.size(), used.size());
  CHECK_EQ(entries.size() - 1, config.objects.size());
  World world(config, {}, table);
  world.step(0.01);
  CHECK_EQ(count, world.objects().size());
  const WorldConfig now = world.config();
  for (std::size_t i = 0; i < now.objects.size(); ++i) CHECK(now.objects[i].parts.empty() && now.objects[i].generator);
}

SRF_TEST(generator_seed_comes_from_the_world_and_the_name) {
  CHECK_EQ(1268118805U, seed_for(0, ""));  // FNV-1a: 다른 컴퓨터에서도 이 값이다
  CHECK_EQ(3663964264U, seed_for(5, "desk/can"));
  const Folder folder;
  const std::string cans = "objects:\n  a: {extends: " + kObjects + "coca_cola_can.yaml}\n  b: {extends: " + kObjects + "coca_cola_can.yaml, pose: {x: 1}}\n  c: {extends: " + kObjects + "coca_cola_can.yaml, pose: {x: 2}, seed: 7}\n";
  const auto looks = [&](const std::string& top) {
    const World world(folder.world(top + cans), {}, library_generators());
    return std::vector<double>{look(*world.find("a")), look(*world.find("b")) , look(*world.find("c"))};
  };
  const auto zero = looks(""), again = looks("seed: 0\n"), five = looks("seed: 5\n");
  CHECK(zero == again);
  CHECK(zero[0] != five[0]);
  CHECK(zero[1] != five[1]);
  CHECK_EQ(zero[2], five[2]);  // 숫자를 적은 물건은 그대로
  CHECK(zero[0] != zero[1]);   // 이름마다 다르다
  // random: 뽑은 숫자가 config 에 남고, 그 숫자로 다시 만들면 같다
  const World world(folder.world("seed: random\n" + cans), {}, library_generators());
  const WorldConfig now = world.config();
  CHECK(now.seed && now.seed->number);
  CHECK_EQ(looks("seed: " + std::to_string(*now.seed->number) + "\n")[0], look(*world.find("a")));
  CHECK_EQ(zero[2], look(*world.find("c")));
}

SRF_TEST(generator_saves_the_name_and_the_seed) {
  const Folder folder;
  const std::string text = "objects:\n  can: {extends: " + kObjects + "coca_cola_can.yaml, seed: random}\n  desk: {extends: " + kObjects + "desk.yaml, pose: {x: 2}, generator: {width: 1.2}}\n  floor: {extends: " + kObjects + "wavy_floor.yaml}\n  tiles: {extends: " + kObjects + "wavy_floor.yaml, generator: {texture: package://srf_simulator/textures/tile_floor.png}}\n";
  World world(folder.world(text), {}, library_generators());
  world.step(0.01);
  const std::string saved = (folder.path / "saved.yaml").string();
  world.config().save(saved, kPackages);
  CHECK(!fs::exists(folder.path / "meshes"));
  const WorldConfig back = WorldConfig::load(saved, kPackages);
  CHECK(back.objects[0].seed && !back.objects[0].seed->random);
  CHECK_NEAR(1.2, back.objects[1].generator->options["width"].as_double(), 1e-12);
  std::ifstream file(saved);
  const std::string written((std::istreambuf_iterator<char>(file)), {});
  CHECK(has(written, "package://srf_simulator/textures/tile_floor.png"));  // 경로는 옮겨도 되는 꼴로
  CHECK(!has(written, kPackages.at("srf_simulator")));
  CHECK(back.objects[0].parts.empty() && back.objects[1].parts.empty());
  const World same(back, {}, library_generators());
  CHECK_EQ(look(*world.find("can")), look(*same.find("can")));
  CHECK_EQ(look(*world.find("desk")), look(*same.find("desk")));
}

SRF_TEST(generator_changes_while_running) {
  const Folder folder;
  const std::string file = "extends: " + kObjects;
  const auto config = [&](const std::string& more) { return folder.world("objects:\n  can: {" + file + "coca_cola_can.yaml, seed: random" + more + "}\n  shelf: {" + file + "drawer_cabinet.yaml, pose: {x: 3}, objects: {can: {" + file + "coca_cola_can.yaml, pose: {z: 1.0}}}}\n"); };
  World world(config(""), {}, library_generators());
  world.step(0.05);
  const double before = look(*world.find("can"));
  CHECK(!world.apply(config("")));  // random 을 다시 읽어도 뽑은 숫자 그대로, 모델도 다시 안 만든다
  CHECK_EQ(before, look(*world.find("can")));
  world.find("can")->move_to({0.5, 0.2, 0.0}, 0.0);
  world.step(0.01);
  CHECK(world.apply(config(", generator: {crushed: true}")));
  CHECK_NEAR(0.5, world.find("can")->pose.x, 1e-3);  // 옮긴 자리에 남는다
  world.step(0.05);
  CHECK_NEAR(0.110, world.find("can")->height, 0.002);
  CHECK(world.apply(config(", generator: {crushed: true}, seed: 3")));
  // 모르는 이름이면 아무것도 바꾸지 않고 멈춘다
  WorldConfig wrong = config("");
  wrong.gravity = 1.0, wrong.objects[1].objects.back().generator = GeneratorConfig{"teapot"};
  CHECK(has(error_of([&] { world.apply(wrong); }), "teapot"));
  CHECK_NEAR(9.81, world.gravity(), 1e-12);
}

SRF_TEST(generator_door_leaves_follow_the_door) {
  const Folder folder;
  std::string swinging;
  for (int seed = 0; seed < 20 && swinging.empty(); ++seed) {
    World world(folder.world("objects: {door: {extends: " + kObjects + "door.yaml, seed: " + std::to_string(seed) + "}}"), {}, library_generators());
    world.step(0.01);
    if (world.physics()->model()->njnt > 0) swinging = std::to_string(seed);
  }
  CHECK(!swinging.empty());
  const auto at = [&](const std::string& pose) { return folder.world("objects: {door: {extends: " + kObjects + "door.yaml, seed: " + swinging + ", pose: {" + pose + "}}}"); };
  World world(at("x: 0"), {}, library_generators());
  world.step(0.01);
  const auto leaf = [&](const World& w) { const auto* d = w.physics()->data(); return std::array<double, 3>{d->xpos[3 * (w.physics()->model()->nbody - 1)], d->xpos[3 * (w.physics()->model()->nbody - 1) + 1], d->xpos[3 * (w.physics()->model()->nbody - 1) + 2]}; };
  world.apply(at("x: 2, y: 1, yaw: 0.5, z: 0.3"));
  world.step(0.01);
  World fresh(at("x: 2, y: 1, yaw: 0.5, z: 0.3"), {}, library_generators());
  fresh.step(0.01);
  for (std::size_t i = 0; i < 3; ++i) CHECK_NEAR(leaf(fresh)[i], leaf(world)[i], 1e-4);
  world.apply(folder.world("objects: {}"));
  world.step(0.01);
  CHECK_EQ(0, static_cast<int>(world.physics()->model()->njnt));  // 문짝도 같이 치워진다
}

SRF_TEST(generator_says_what_is_wrong) {
  const Folder folder;
  const auto said = [&](const std::string& fields, const Generators& table) {
    return error_of([&] { World world(folder.world("objects: {can: {" + fields + "}}"), {}, table); });
  };
  const Generators table = library_generators();
  const std::string can = "extends: " + kObjects + "coca_cola_can.yaml";
  CHECK_EQ(std::string(), said(can, table));
  CHECK(has(said(can, {}), "library_generators"));
  CHECK(has(said(can + ", generator: {name: teapot}", table), "extends"));  // 이름은 물건 파일에만
  CHECK(has(said(can + ", generator: {squashed: true}", table), "crushed"));  // 아는 칸을 말한다
  CHECK(has(said(can + ", generator: {crushed: 3}", table), "crushed"));
  CHECK(has(said("extends: " + kObjects + "desk.yaml, generator: {width: -1}", table), "0 보다"));
  CHECK(has(said("extends: " + kObjects + "emong_carton_choco.yaml, generator: {flavor: mint}", table), "matcha"));
  CHECK(has(said("extends: " + kObjects + "wavy_floor.yaml, generator: {texture: none.png}", table), "그림 파일이 없다"));
  CHECK(has(said(can + ", shape: box, size: [1, 1, 1]", table), "generator"));
  CHECK(has(said(can + ", seed: -1", table), "seed"));
  CHECK(has(said(can + ", seed: 1.5", table), "seed"));
  CHECK(has(said("extends: " + kObjects + "box.yaml, seed: 1", table), "seed"));
}

// 책상 위 물건 · 화분: 보이는 데까지 부딪히고 (광선도 맞고), 팔을 뻗고도 서 있다
SRF_TEST(generator_tall_objects_are_solid_and_stand) {
  const Folder folder;
  const std::map<std::string, double> top{{"monitor", 0.2}, {"laptop", 0.12}, {"desk_lamp", 0.25}, {"olive_tree", 1.0}};
  for (const auto& [name, height] : top)
    for (int seed = 0; seed < 8; ++seed) {
      World world(folder.world("objects:\n  it: {extends: " + kObjects + name + ".yaml, seed: " + std::to_string(seed) + "}\n"), {}, library_generators());
      for (int i = 0; i < 200; ++i) world.step(0.01);
      const auto& it = *world.objects().front();
      CHECK(std::hypot(it.pose.x, it.pose.y) < 0.01);
      CHECK(it.orientation[1] * it.orientation[1] + it.orientation[2] * it.orientation[2] < 1e-3);  // 3.6° 안
      bool hit = false;
      for (int k = -60; k <= 60; ++k) if (const double far = world.physics()->ray({-3.0, k * 0.01, height}, {1.0, 0.0, 0.0}, {1, 1, 1, 1, 1, 1}); far > 0.0 && far < 6.0) hit = true;
      CHECK(hit);
    }
}

// 파일의 의자는 45 cm 다: 부딪히고 광선에 맞는다. 파일의 러그는 바닥 위에 있다
SRF_TEST(generator_stool_is_solid_and_rug_is_flat) {
  const Folder folder;
  for (const char* seed : {"1", "2", "3", "4"}) {
    World world(folder.world("objects:\n  stool: {extends: " + kObjects + "stool.yaml, seed: " + seed + "}\n  rug: {extends: " + kObjects + "rug.yaml, pose: {x: 5}, seed: " + seed + "}\n"), {}, library_generators());
    world.step(0.01);
    CHECK(world.physics()->ray({0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}, {1, 1, 1, 1, 1, 1}) < 0.56);
    std::vector<RobotVisual> visuals;
    world.objects().at(1)->visuals(visuals);
    for (const auto& v : visuals) if (v.mesh) for (const auto& p : v.mesh->positions) CHECK(p[2] > 0.0);
  }
}
