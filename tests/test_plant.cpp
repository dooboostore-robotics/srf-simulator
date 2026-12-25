// 공장 물건 (지게차 · 컨베이어): 번호마다 다르고, 물성이 다 있고, 놓으면 서 있고, 포크는 붙들려 있고, 벨트는 나른다
#include <filesystem>
#include <fstream>

#include "srf_engine/math.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/conveyor/conveyor.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"
#include "variation.hpp"

namespace {

using namespace srf_simulator;

const Packages kPackages = with_simulator_package({});
const std::string kObjects = "package://srf_simulator/objects/";

const std::vector<std::string> kNames{"office_chair", "forklift", "conveyor", "worker", "jumbo_bag", "pallet", "pallet_boxes", "box_stack", "bale", "steel_column", "bollard", "roller_shutter", "hopper", "baler", "wheelie_bin", "mesh_cage", "workbench", "fire_extinguisher", "sorting_basket"};  // sign 은 그림이 고르는 것이라 번호로는 안 다르다

World world_of(const std::string& yaml) {
  const std::string path = "/tmp/srf_test_plant.yaml";  // 글만 넘긴다
  return World(WorldConfig::load(path, kPackages, {{path, yaml}}), {}, library_generators());
}

std::size_t triangles(const World& world) {
  std::size_t count = 0;
  for (const auto& object : world.objects()) {
    std::vector<RobotVisual> visuals;
    object->visuals(visuals);
    for (const auto& v : visuals) if (v.mesh) count += v.mesh->indices.size() / 3;
  }
  return count;
}

}  // namespace

SRF_TEST(plant_objects_differ_by_seed_and_stay_small) {
  for (const std::string& name : kNames) {
    std::set<std::uint64_t> looks;
    std::size_t most = 0;
    for (int seed = 0; seed < 8; ++seed) {
      const std::string yaml = "objects:\n  it: {extends: " + kObjects + name + ".yaml, seed: " + std::to_string(seed) + "}\n";
      const World world = world_of(yaml), again = world_of(yaml);
      const auto hash = [](const World& made) {  // 안의 물건까지
        std::uint64_t out = 0;
        for (const auto& object : made.objects()) out = out * 1099511628211ULL + variation::look_hash(*object);
        return out;
      };
      const std::uint64_t look = hash(world);
      CHECK_EQ(look, hash(again));
      looks.insert(look), most = std::max(most, triangles(world));
    }
    std::printf("  %s: %zu / 8, 삼각형 %zu 까지\n", name.c_str(), looks.size(), most);
    CHECK_EQ(looks.size(), std::size_t{8});
    CHECK(most <= 10000);
  }
}

SRF_TEST(plant_files_say_every_physical_value) {
  for (const std::string& name : kNames) {
    const ObjectConfig config = ObjectConfig::load(kPackages.at("srf_simulator") + "/objects/" + name + ".yaml", kPackages);
    const auto full = [](const ObjectPhysics& p, bool moves) { return p.friction && p.restitution && p.contact_time && (!moves || p.mass); };
    CHECK(full(config.physics, config.body_type == BodyType::Dynamic));
    const std::function<void(const ObjectConfig&)> each = [&](const ObjectConfig& object) {
      for (const auto& child : object.objects) CHECK(full(child.physics, true) || child.name == "forks"), each(child);
    };
    each(config);
  }
}

SRF_TEST(plant_forklift_stands_and_holds_its_forks) {
  World world = world_of("objects:\n  truck: {extends: " + kObjects + "forklift.yaml}\n  raised: {extends: " + kObjects + "forklift.yaml, pose: {y: 4}, objects: {forks: {joint: {position: 1.0}}}}\n");
  for (int i = 0; i < 200; ++i) world.step(0.01);
  const auto *truck = world.find("truck"), *raised = world.find("raised"), *forks = world.find("raised/forks");
  CHECK(std::hypot(truck->pose.x, truck->pose.y) < 0.005 && std::abs(truck->z) < 0.01);
  CHECK(truck->orientation[1] * truck->orientation[1] + truck->orientation[2] * truck->orientation[2] < 1e-4);
  CHECK_NEAR(1.06, forks->z, 0.02);
  // 무게 중심이 두 축 (−0.72 · 0.45) 사이, 낮게
  const auto* model = world.physics()->model();
  const int body = world.physics()->body(dynamic_cast<const Solid*>(truck)->body);
  const double* com = world.physics()->data()->subtree_com + 3 * body;
  std::printf("  지게차 %.0f kg, 무게 중심 x %.2f z %.2f\n", model->body_subtreemass[body], com[0], com[2]);
  CHECK_NEAR(2850.0, model->body_subtreemass[body], 1.0);
  CHECK(com[0] - truck->pose.x > -0.5 && com[0] - truck->pose.x < 0.1 && com[2] < 0.7);
  (void)raised;
}

SRF_TEST(plant_conveyor_carries_what_lies_on_it) {
  World world = world_of("objects:\n  line: {extends: " + kObjects + "conveyor.yaml, generator: {length: 3.0, width: 0.6}, objects: {belt: {generator: {length: 3.0, width: 0.6}}}}\n"
                         "  crate: {body_type: dynamic, mass: 2, shape: box, size: [0.2, 0.2, 0.2], pose: {x: -1.0, z: 0.862}}\n");
  for (int i = 0; i < 100; ++i) world.step(0.01);
  const auto* crate = world.find("crate");
  const double from = crate->pose.x;
  for (int i = 0; i < 300; ++i) world.step(0.01);
  CHECK_NEAR(0.35 * 3.0, crate->pose.x - from, 0.02);
  CHECK_NEAR(0.86, crate->z, 0.005);
  const auto* belt = world.find("line/belt");
  CHECK(std::abs(belt->pose.x) < 0.001);  // 벨트 자리는 그대로
  dynamic_cast<ConveyorBelt*>(const_cast<WorldObject*>(belt))->speed = 0.0;
  for (int i = 0; i < 50; ++i) world.step(0.01);
  const double stopped = crate->pose.x;
  for (int i = 0; i < 100; ++i) world.step(0.01);
  CHECK_NEAR(stopped, crate->pose.x, 0.002);
  const WorldConfig saved = world.config();
  for (const auto& object : saved.objects) if (object.name == "line") CHECK_EQ(0.0, object.objects.front().joint->position);  // 도는 벨트는 옮긴 것이 아니다
}

SRF_TEST(plant_sizes_follow_the_seed_and_parts_agree) {
  std::set<int> lengths, forks;
  for (int seed = 0; seed < 8; ++seed) {
    World world = world_of("objects:\n  line: {extends: " + kObjects + "conveyor.yaml, seed: " + std::to_string(seed) + "}\n  truck: {extends: " + kObjects + "forklift.yaml, seed: " + std::to_string(seed) + ", pose: {y: 5}}\n");
    world.step(0.01);
    const auto reach = [&](const std::string& name) {  // 보이는 모양의 +x 끝
      double out = 0.0;
      std::vector<RobotVisual> visuals;
      world.find(name)->visuals(visuals);
      for (const auto& v : visuals) if (v.mesh) for (const auto& p : v.mesh->positions) out = std::max(out, v.transform.translation.x + p[0]);
      return out;
    };
    CHECK_NEAR(reach("line"), reach("line/belt"), 0.03);  // 벨트는 제 틀의 길이
    lengths.insert(static_cast<int>(std::lround(200.0 * reach("line/belt")))), forks.insert(static_cast<int>(std::lround(100.0 * reach("truck/forks"))));
  }
  CHECK(lengths.size() >= 3 && forks.size() >= 3);
}

SRF_TEST(plant_wheels_roll_and_steer) {
  World world = world_of("objects:\n  parked: {extends: " + kObjects + "forklift.yaml}\n"
                         "  loose: {extends: " + kObjects + "forklift.yaml, pose: {y: 5}, objects: {front_left: {joint: {friction: 5}}, front_right: {joint: {friction: 5}}}}\n"
                         "  turned: {extends: " + kObjects + "forklift.yaml, pose: {y: 12}, objects: {front_left: {joint: {friction: 5}}, front_right: {joint: {friction: 5}}, steer_left: {joint: {position: 0.5}}, steer_right: {joint: {position: 0.75}}}}\n"
                         "  chair: {extends: " + kObjects + "office_chair.yaml, pose: {y: -4}}\n");
  auto& physics = *world.physics();
  const auto push = [&](const std::string& name, double fx) { physics.data()->xfrc_applied[6 * physics.body(dynamic_cast<const Solid*>(world.find(name))->body)] = fx; };
  for (int i = 0; i < 200; ++i) world.step(0.01);
  CHECK(std::hypot(world.find("chair")->pose.x, world.find("chair")->pose.y + 4.0) < 0.01);  // 안 밀면 안 구른다
  const auto* seat = world.find("chair/seat");
  const double before = seat->pose.theta;
  for (const auto* name : {"parked", "loose", "turned"}) push(name, 1500.0);
  push("turned", 3000.0);
  push("chair", 6.0);
  physics.data()->xfrc_applied[6 * physics.body(dynamic_cast<const Solid*>(seat)->body) + 5] = 1.0;  // N·m
  for (int i = 0; i < 300; ++i) world.step(0.01);
  std::printf("  지게차 1500 N 3 초: 브레이크 %.3f m, 풀면 %.2f m, 꺾으면 (%.2f, %.2f) m 각 %.2f, 의자 6 N %.2f m, 앉는 판 %.2f rad\n", world.find("parked")->pose.x, world.find("loose")->pose.x, world.find("turned")->pose.x, world.find("turned")->pose.y - 12.0,
              world.find("turned")->pose.theta, world.find("chair")->pose.x, seat->pose.theta - before);
  CHECK(std::abs(world.find("parked")->pose.x) < 0.08);  // MuJoCo 의 관절 마찰은 밀리는 동안 조금씩 기어간다
  CHECK(world.find("loose")->pose.x > 0.5 && std::abs(world.find("loose")->pose.y - 5.0) < 0.05);
  CHECK(std::abs(world.find("turned")->pose.theta) > 0.1);
  CHECK(world.find("chair")->pose.x > 0.3);
  CHECK(std::abs(seat->pose.theta - before) > 0.3 && std::abs(world.find("chair")->z) < 0.01);
}

SRF_TEST(plant_things_with_a_file_of_their_own_differ) {  // 조각은 부모의 번호, 제 파일이 있는 것은 제 번호
  const World world = world_of("objects:\n  line:\n    extends: " + kObjects + "conveyor.yaml\n    objects:\n      can_a: {extends: " + kObjects + "coca_cola_can.yaml, pose: {z: 0.9}}\n      can_b: {extends: " + kObjects + "coca_cola_can.yaml, pose: {x: 0.3, z: 0.9}}\n");
  const auto seed = [&](const std::string& name) { return dynamic_cast<const Solid*>(world.find(name))->seed; };
  CHECK_EQ(seed("line"), seed("line/belt"));
  CHECK(seed("line/can_a") != seed("line/can_b") && seed("line/can_a") != seed("line"));
}

SRF_TEST(plant_objects_stand_where_they_are_put_and_weigh_what_they_look) {
  for (const std::string& name : kNames) {
    for (int seed = 0; seed < 8; ++seed) {
      World world = world_of("seed: " + std::to_string(seed) + "\nobjects:\n  it: {extends: " + kObjects + name + ".yaml}\n");
      for (int i = 0; i < 200; ++i) world.step(0.01);
      const auto* it = dynamic_cast<const Solid*>(world.find("it"));
      const double moved = std::hypot(it->pose.x, it->pose.y), tilt = std::hypot(it->orientation[1], it->orientation[2]);
      if (moved > 0.01 || std::abs(it->z) > 0.015 || tilt > 0.01) std::printf("  %s %d: %.4f m · 높이 %.4f · 기울기 %.4f\n", name.c_str(), seed, moved, it->z, tilt);
      CHECK(moved < 0.01 && std::abs(it->z) < 0.03 && tilt < 0.01);
      if (seed != 0) continue;
      double x[2]{1e9, -1e9}, y[2]{1e9, -1e9}, z[2]{1e9, -1e9};  // 보이는 모양을 담는 상자
      for (const auto& object : world.objects()) {
        std::vector<RobotVisual> visuals;
        object->visuals(visuals);
        for (const auto& v : visuals) if (v.mesh) for (const auto& p : v.mesh->positions) {
          const auto q = srf_engine::math::apply(v.transform, srf_engine::msgs::Point{p[0], p[1], p[2]});
          x[0] = std::min(x[0], q.x), x[1] = std::max(x[1], q.x), y[0] = std::min(y[0], q.y), y[1] = std::max(y[1], q.y), z[0] = std::min(z[0], q.z), z[1] = std::max(z[1], q.z);
        }
      }
      std::printf("  %s: %.2f × %.2f × %.2f m\n", name.c_str(), x[1] - x[0], y[1] - y[0], z[1] - z[0]);
      if (name == "hopper") CHECK_NEAR(2.1, z[1], 0.03);  // 높이, 벌어진 윗입 (통은 1.2 m)
      if (name == "hopper") CHECK_NEAR(1.64, y[1] - y[0], 0.03);
      if (name == "baler") CHECK_NEAR(3.0, z[1], 0.1);
      if (name == "baler") CHECK_NEAR(2.5, y[1] - y[0], 0.15);
      if (it->is_static) continue;
      const double mass = world.physics()->model()->body_subtreemass[world.physics()->body(it->body)], density = mass / ((x[1] - x[0]) * (y[1] - y[0]) * (z[1] - z[0]));
      std::printf("  %s: %.1f kg, %.2f × %.2f × %.2f m, %.0f kg/m³\n", name.c_str(), mass, x[1] - x[0], y[1] - y[0], z[1] - z[0], density);
      CHECK(density > 10.0 && density < 1000.0);
    }
  }
}

SRF_TEST(plant_goods_have_a_side_without_a_brand) {
  std::set<std::string> pictures;
  for (const std::string name : {"coca_cola_can", "pokemon_soda_bottle", "emong_carton_choco"}) {
    for (int seed = 0; seed < 3; ++seed) {
      const auto look = [&](const std::string& brand) {
        const World world = world_of("objects:\n  it: {extends: " + kObjects + name + ".yaml, seed: " + std::to_string(seed) + ", generator: {brand: " + brand + "}}\n");
        std::vector<RobotVisual> visuals;
        world.find("it")->visuals(visuals);
        return visuals;
      };
      const auto plain = look("false"), real = look("true");
      CHECK_EQ(real.size(), plain.size());  // 모양은 같다
      for (const auto& v : plain) {
        CHECK(v.texture.find("_wrap") == std::string::npos && v.texture.find("emong_190ml_front") == std::string::npos && v.texture.find("emong_190ml_side") == std::string::npos);
        if (v.texture.find("plain_") != std::string::npos) CHECK(std::filesystem::exists(v.texture)), pictures.insert(v.texture);
      }
    }
  }
  CHECK_EQ(std::size_t{3 + 3 + 9}, pictures.size());
}
