// 물건 파일의 one_of · seed: 고르는 것이 되풀이되나, 저장 · 도는 중 바꾸기
#include <unistd.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>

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
  fs::path path = fs::temp_directory_path() / ("srf_simulator_test_seed_" + std::to_string(::getpid()));
  Folder() { fs::remove_all(path), fs::create_directories(path); }
  ~Folder() { fs::remove_all(path); }
  WorldConfig world(const std::string& yaml, const std::string& name = "w.yaml") const {
    const std::string file = (path / name).string();
    return WorldConfig::load(file, kPackages, {{file, yaml}});
  }
};

// 보이는 모양: 메시의 점 · 방향 · 색을 다 더한 것
double look(const WorldObject& object) {
  std::vector<RobotVisual> visuals;
  object.visuals(visuals);
  double sum = 0.0, weight = 1.0;
  for (const auto& v : visuals) {
    sum += weight * (v.color[0] + 2.0 * v.color[1] + 3.0 * v.color[2] + v.size[0] + v.size[1] + 5.0 * v.transform.rotation.z);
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

SRF_TEST(seed_comes_from_the_world_and_the_name) {
  CHECK_EQ(1268118805U, seed_for(0, ""));  // FNV-1a: 다른 컴퓨터에서도 이 값이다
  CHECK_EQ(3663964264U, seed_for(5, "desk/can"));
  const Folder folder;
  const std::string cans = "objects:\n  a: {extends: " + kObjects + "pokemon_soda_bottle.yaml}\n  b: {extends: " + kObjects + "pokemon_soda_bottle.yaml, pose: {x: 1}}\n  c: {extends: " + kObjects + "pokemon_soda_bottle.yaml, pose: {x: 2}, seed: 7}\n";
  const auto looks = [&](const std::string& top) {
    const World world(folder.world(top + cans));
    return std::vector<double>{look(*world.find("a")), look(*world.find("b")) , look(*world.find("c"))};
  };
  const auto none = looks(""), zero = looks("seed: 0\n"), five = looks("seed: 5\n");
  CHECK_EQ(none[0], none[1]);  // 아무 데도 seed 가 없으면 모두 one_of 밖의 모양 = seed 0
  CHECK_EQ(none[0], look(*World(folder.world("objects: {a: {extends: " + kObjects + "pokemon_soda_bottle.yaml, seed: 0}}")).find("a")));
  CHECK(zero[0] != five[0]);
  CHECK(zero[1] != five[1]);
  CHECK_EQ(zero[2], five[2]);  // 숫자를 적은 물건은 그대로
  CHECK(zero[0] != zero[1]);   // 이름마다 다르다
  // random: 뽑은 숫자가 config 에 남고, 그 숫자로 다시 만들면 같다
  const World world(folder.world("seed: random\n" + cans));
  const WorldConfig now = world.config();
  CHECK(now.seed && now.seed->number);
  CHECK_EQ(looks("seed: " + std::to_string(*now.seed->number) + "\n")[0], look(*world.find("a")));
  CHECK_EQ(zero[2], look(*world.find("c")));
}

// one_of: seed 0 은 바로 적은 모양, 1 부터는 one_of 에서 다른 칸을 덮은 모양
SRF_TEST(one_of_is_chosen_by_the_seed) {
  const Folder folder;
  const auto world = [&](const std::string& fields, const std::string& file = "coca_cola_can") {
    return folder.world("objects: {can: {extends: " + kObjects + file + ".yaml" + fields + "}}");
  };
  const auto seen = [&](const std::string& fields, const std::string& file = "coca_cola_can") { return look(*World(world(fields, file)).find("can")); };
  for (const char* file : {"coca_cola_can", "coca_cola_can_crushed", "plain_can", "plain_can_crushed"}) {
    std::set<double> looks;
    const int count = has(file, "crushed") ? 8 : 6;
    for (int seed = 0; seed < count; ++seed) looks.insert(seen(", seed: " + std::to_string(seed), file));
    CHECK_EQ(static_cast<std::size_t>(count), looks.size());
    CHECK_EQ(seen(", seed: 1", file), seen(", seed: " + std::to_string(count + 1), file));  // 나머지로 고른다
  }
  // 도는 중: seed 를 바꾸면 다른 모양이 되고 자리는 남는다
  World running(world(", seed: 0"));
  running.step(0.01);
  running.find("can")->move_to({0.5, 0.2, 0.0}, 0.0);
  running.step(0.01);
  CHECK(!running.apply(world(", seed: 0")));
  CHECK(running.apply(world(", seed: 2")));
  CHECK_NEAR(0.5, running.find("can")->pose.x, 1e-3);
  CHECK_EQ(seen(", seed: 2"), look(*running.find("can")));
  // 저장: 물려받은 모양은 다시 적지 않고, 뽑은 숫자로 같은 것이 된다
  const World random(world(", seed: random"));
  const std::string saved = (folder.path / "one_of.yaml").string();
  random.config().save(saved, kPackages);
  std::ifstream file(saved);
  CHECK(!has(std::string((std::istreambuf_iterator<char>(file)), {}), "one_of"));
  CHECK_EQ(look(*random.find("can")), look(*World(WorldConfig::load(saved, kPackages)).find("can")));
  // 물려받는 쪽: 공통 조각을 덮으면 모든 모양에, 모양을 빼고 더할 수 있다
  const auto edited = world(", parts: {top: {color: [1, 0, 0]}}, one_of: {shape_6: null, mine: {parts: {top: null}}}").objects.at(0);
  CHECK_EQ(std::size_t{5}, edited.one_of.size());
  CHECK_EQ(std::string("mine"), edited.one_of.back().name);
  CHECK_EQ(std::size_t{4}, edited.one_of.back().parts.size());
  CHECK_NEAR(1.0, edited.one_of.front().parts.at(1).second.color[0], 1e-12);
  CHECK_EQ(std::size_t{5}, edited.shape(0).parts.size());  // 0 = 물건에 바로 적은 모양
  CHECK_EQ(std::string("mine"), edited.shape(5).name);
  CHECK(&edited.shape(6) == &edited.shape(0));
  // 다른 파일의 물건으로 바꿔 저장해도 (one_of 의 이름이 겹친다) 모양마다 그대로다
  const auto swapped = folder.path / "swapped.yaml";
  const std::string base = (folder.path / "base.yaml").string();
  world("", "barrel").save(base, kPackages);
  WorldConfig other = WorldConfig::load(base, kPackages);
  other.objects.at(0) = world("", "bale").objects.at(0);
  other.save_changes(swapped.string(), kPackages);
  const auto back = WorldConfig::load(swapped.string(), kPackages).objects.at(0);
  CHECK_EQ(other.objects.at(0).one_of.size(), back.one_of.size());
  for (std::uint32_t seed = 0; seed <= back.one_of.size(); ++seed) {
    CHECK_EQ(other.objects.at(0).shape(seed).parts.size(), back.shape(seed).parts.size());
    for (const auto& [name, part] : other.objects.at(0).shape(seed).parts) {
      const auto& parts = back.shape(seed).parts;
      const auto same = std::find_if(parts.begin(), parts.end(), [&](const auto& entry) { return entry.first == name; });
      CHECK(same != parts.end() && same->second.color == part.color && same->second.mesh_file == part.mesh_file && same->second.a == part.a && same->second.yaw == part.yaw);
    }
  }
  // 틀린 것은 자리를 말한다
  const auto said = [&](const std::string& fields) { return error_of([&] { (void)world(fields); }); };
  CHECK(has(said(", one_of: {shape_2: {mass: 1}}"), "shape_2"));
  CHECK(has(said(", one_of: {shape_2: {parts: {solid: null}}}"), "collides"));
  CHECK(has(said(", one_of: {shape_2: {parts: {body: {mesh: none.obj}}}}"), "none.obj"));
}

SRF_TEST(door_leaves_follow_the_door) {
  const Folder folder;
  const auto at = [&](const std::string& pose) { return folder.world("objects: {door: {extends: " + kObjects + "door.yaml, seed: 1, pose: {" + pose + "}}}"); };
  World world(at("x: 0"));
  world.step(0.01);
  const auto leaf = [&](const World& w) { const auto* d = w.physics()->data(); return std::array<double, 3>{d->xpos[3 * (w.physics()->model()->nbody - 1)], d->xpos[3 * (w.physics()->model()->nbody - 1) + 1], d->xpos[3 * (w.physics()->model()->nbody - 1) + 2]}; };
  world.apply(at("x: 2, y: 1, yaw: 0.5, z: 0.3"));
  world.step(0.01);
  World fresh(at("x: 2, y: 1, yaw: 0.5, z: 0.3"));
  fresh.step(0.01);
  for (std::size_t i = 0; i < 3; ++i) CHECK_NEAR(leaf(fresh)[i], leaf(world)[i], 1e-4);
  world.apply(folder.world("objects: {}"));
  world.step(0.01);
  CHECK_EQ(0, static_cast<int>(world.physics()->model()->njnt));  // 문짝도 같이 치워진다
}

// 책상 위 물건 · 화분: 보이는 데까지 부딪히고 (광선도 맞고), 팔을 뻗고도 서 있다
SRF_TEST(tall_objects_are_solid_and_stand) {
  const Folder folder;
  const std::map<std::string, double> top{{"monitor", 0.2}, {"laptop", 0.12}, {"desk_lamp", 0.25}, {"olive_tree", 1.0}};
  for (const auto& [name, height] : top)
    for (int seed = 0; seed < 8; ++seed) {
      World world(folder.world("objects:\n  it: {extends: " + kObjects + name + ".yaml, seed: " + std::to_string(seed) + "}\n"));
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
SRF_TEST(stool_is_solid_and_rug_is_flat) {
  const Folder folder;
  for (const char* seed : {"1", "2", "3", "4"}) {
    World world(folder.world("objects:\n  stool: {extends: " + kObjects + "stool.yaml, seed: " + seed + "}\n  rug: {extends: " + kObjects + "rug.yaml, pose: {x: 5}, seed: " + seed + "}\n"));
    world.step(0.01);
    CHECK(world.physics()->ray({0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}, {1, 1, 1, 1, 1, 1}) < 0.56);
    std::vector<RobotVisual> visuals;
    world.objects().at(1)->visuals(visuals);
    for (const auto& v : visuals) if (v.mesh) for (const auto& p : v.mesh->positions) CHECK(p[2] > 0.0);
  }
}
