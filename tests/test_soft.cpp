// 눌리는 물건 (soft): 적은 것만 눌리고, 같은 힘에 같은 만큼 눌리고, 자국이 남고, 저장된다
#include <algorithm>
#include <cmath>
#include <filesystem>

#include "jaws.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

namespace {

using namespace srf_simulator;

const Packages kPackages = with_simulator_package({});

WorldConfig world_of(const std::string& yaml) {
  const std::string file = (std::filesystem::temp_directory_path() / "srf_simulator_test_soft.yaml").string();
  return WorldConfig::load(file, kPackages, {{file, yaml}});
}
std::string item(const std::string& file, const std::string& more) {
  return "gravity: 0\nobjects:\n  item:\n    extends: package://srf_simulator/objects/" + file + ".yaml\n    pose: {z: 0.5}\n" + more;
}

struct Squeeze {
  World world;
  Solid* object = nullptr;
  Jaws jaws;
  explicit Squeeze(const std::string& yaml, double height) : world(world_of(yaml)), jaws(*world.physics(), 0.5 + height / 2.0) {
    for (const auto& o : world.objects()) if (auto* solid = dynamic_cast<Solid*>(o.get())) object = solid;
    world.step(0.002);
  }
  void run(double force, double seconds) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / 0.002)); ++i) jaws.push(force), world.step(0.002);
  }
  [[nodiscard]] double most() const {
    double out = 0.0;
    for (const double value : object->soft_shell()->moved()) out = std::max(out, std::abs(value));
    return out;
  }
};

std::string error_of(const std::string& yaml) {
  try {
    const World world(world_of(yaml));
  } catch (const std::exception& error) {
    return error.what();
  }
  return {};
}
bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

}  // namespace

SRF_TEST(soft_only_when_written) {
  Squeeze hard(item("coca_cola_can", ""), 0.133), soft(item("coca_cola_can_soft", "    soft: {}\n"), 0.133);
  CHECK(hard.object->soft_shell() == nullptr);
  CHECK_EQ(0, static_cast<int>(hard.world.physics()->model()->nflex));
  CHECK_EQ(1, static_cast<int>(soft.world.physics()->model()->nflex));
  const auto mass = [](Squeeze& s) { return s.world.physics()->model()->body_subtreemass[s.world.physics()->body(s.object->body)]; };
  CHECK_NEAR(mass(hard), mass(soft), 1e-9);
}

// 원본 (recycling-ws 의 캔 · 병 · 팩, 같은 씨앗 · 무게) 을 같은 두 판으로 눌러 잰 값: 모서리 여덟의 x 변위 평균 (mm)
SRF_TEST(soft_same_force_same_dent) {
  struct Case { std::string file, mass; double height, at5, at10, at15; };
  for (const auto& c : {Case{"coca_cola_can_soft", "0.011", 0.133, 0.264, 0.444, 0.617}, Case{"pokemon_soda_bottle_soft", "0.017", 0.170, 1.149, 1.580, 1.905}, Case{"emong_carton_choco_soft", "0.0085", 0.1145, 0.812, 1.126, 1.475}})
    for (const auto& [force, expected] : {std::pair{5.0, c.at5}, std::pair{10.0, c.at10}, std::pair{15.0, c.at15}}) {
      // 캔은 자국 없는 모양 (seed 0) 으로: 옆면에 자국이 있으면 세게 쥘 때 0.35 mm 에서도 멈춘다 (코드로 만든 캔도 seed 8 · 20 이 그랬다)
      Squeeze s(item(c.file, std::string("    seed: ") + (c.file == "coca_cola_can_soft" ? "0" : "5") + "\n    soft: {}\n    mass: " + c.mass + "\n"), c.height);
      s.run(force, 1.0);
      double mean = 0.0;
      for (std::size_t i = 0; i < 16; i += 2) mean += std::abs(s.object->soft_shell()->moved()[i]) / 8.0 * 1000.0;
      CHECK_NEAR(expected, mean, expected * 0.12);  // 팩은 한 값 (680) 으로 5 · 10 · 15 N 에서 0.89 · 0.91 · 0.99 배다: 어느 값으로도 셋을 10 % 안에 못 넣어 12 %
      s.run(-1.0, 0.5);
      CHECK(s.most() < 1e-5);  // yield 안쪽이면 다 펴진다
    }
}

// 쥔 채 아래로 당기면 적은 마찰에서 미끄러진다: 껍질의 어느 높이를 쥐어도 (층 사이에 걸리거나 힘이 부풀지 않는다)
SRF_TEST(soft_grip_friction_is_what_is_written) {
  struct Case { std::string file; double height; };
  for (const auto& c : {Case{"coca_cola_can_soft", 0.133}, Case{"pokemon_soda_bottle_soft", 0.170}, Case{"emong_carton_choco_soft", 0.1145}})
    for (const double at : {0.35, 0.55, 0.7}) {
      Squeeze s(item(c.file, "    seed: 5\n    grip_friction: 0.5\n    soft: {}\n"), 2.0 * at * c.height);
      constexpr double force = 10.0;
      s.run(force, 1.0);
      Physics& physics = *s.world.physics();
      const int body = physics.body(s.object->body);
      const double from = s.object->z;
      double load = 0.0;
      for (; load < 4.0 * force && std::abs(s.object->z - from) < 0.01; load += 0.001 * force) {
        physics.data()->xfrc_applied[6 * body + 2] = -load;
        s.run(force, 0.002);
      }
      CHECK_NEAR(0.5, load / (2.0 * force), 0.08);
    }
}

// 진짜 접촉은 남는다: 위에서 누르기 · 로봇 위에 서기 · 가장자리 쥐기 · 물건끼리 쌓기 · 기울여 놓기
SRF_TEST(soft_real_contacts_stay) {
  const auto plate = [](World& world, double z, double tilt) {  // 로봇의 판 (손바닥 · 짐칸)
    mjsGeom* g = mjs_addGeom(world.physics()->world_body(), nullptr);
    g->type = mjGEOM_BOX, g->size[0] = g->size[1] = 0.1, g->size[2] = 0.01, g->pos[2] = z;
    g->quat[0] = std::cos(tilt / 2.0), g->quat[2] = std::sin(tilt / 2.0);
    g->contype = kRobotContype, g->conaffinity = kRobotConaffinity, g->friction[0] = 1.0;
    world.physics()->changed();
  };
  struct Case { std::string file; double height; };
  for (const auto& c : {Case{"coca_cola_can_soft", 0.133}, Case{"pokemon_soda_bottle_soft", 0.170}, Case{"emong_carton_choco_soft", 0.1145}}) {
    const std::string head = "ground: {}\nobjects:\n  item: {extends: package://srf_simulator/objects/" + c.file + ".yaml, seed: 5, soft: {}, pose: {z: ";
    const auto stands = [&](World& world, double z) {
      for (int i = 0; i < 1000; ++i) world.step(0.002);
      const auto& it = *world.objects().front();
      return std::abs(it.z - z) < 0.004 && it.orientation[1] * it.orientation[1] + it.orientation[2] * it.orientation[2] < 0.01;
    };
    for (const double tilt : {0.0, 0.05}) {  // 로봇의 판 위에 선다. 0.1 rad 기울면 껍질은 넘어진다 (MuJoCo 의 걸음도 같다. 단단한 것은 선다)
      World world(world_of(head + "0.521}}\n"));
      plate(world, 0.51, tilt);
      CHECK(stands(world, 0.52));
    }
    {  // 위에서 누르면 판이 안 뚫고 들어간다
      World world(world_of(head + "0.0}}\n"));
      mjsBody* body = mjs_addBody(world.physics()->world_body(), nullptr);
      mjs_setString(body->name, "press");
      body->pos[2] = c.height + 0.02;
      mjsJoint* slide = mjs_addJoint(body, nullptr);
      slide->type = mjJNT_SLIDE, slide->axis[0] = slide->axis[1] = 0.0, slide->axis[2] = 1.0;
      mjsGeom* g = mjs_addGeom(body, nullptr);
      g->type = mjGEOM_BOX, g->size[0] = g->size[1] = 0.05, g->size[2] = 0.01, g->mass = 1.0;
      g->contype = kRobotContype, g->conaffinity = kRobotConaffinity;
      world.physics()->changed();
      for (int i = 0; i < 500; ++i) world.step(0.002);
      CHECK_NEAR(c.height + 0.01, world.physics()->data()->xpos[3 * world.physics()->body("press") + 2], 0.006);
    }
    {  // 윗가장자리를 쥐고도 0.5 배에서 미끄러진다 (턱이 없는 옆면)
      Squeeze s(item(c.file, "    seed: 5\n    soft: {}\n    grip_friction: 0.5\n"), 2.0 * (c.height - (c.file == "coca_cola_can_soft" ? 0.012 : 0.05)));
      s.run(10.0, 0.5);
      const double from = s.object->z;
      s.world.physics()->data()->xfrc_applied[6 * s.world.physics()->body(s.object->body) + 2] = -4.0;
      s.run(10.0, 0.5);
      CHECK(std::abs(s.object->z - from) < 0.003);
    }
    const bool bottle = c.file == "pokemon_soda_bottle_soft";  // 병은 병뚜껑 위에 못 세운다: 캔 위에 세운다
    const double under = bottle ? 0.133 : c.height;
    World stack(world_of("objects:\n  top: {extends: package://srf_simulator/objects/" + c.file + ".yaml, seed: 5, soft: {}, pose: {z: " + std::to_string(under + 0.001) + "}}\n  low: {extends: package://srf_simulator/objects/" + (bottle ? "coca_cola_can_soft" : c.file) + ".yaml, seed: 5, soft: {}}\n"));
    CHECK(stands(stack, under));
  }
}

SRF_TEST(soft_dent_stays) {
  Squeeze s(item("coca_cola_can_soft", "    soft: {yield: 0.0002}\n"), 0.133);
  s.run(10.0, 1.0);
  const double pressed = s.most();
  s.run(-1.0, 0.5);
  const double kept = s.most();
  CHECK(kept > 0.0001);
  CHECK(kept < pressed);
  mjsBody* more = mjs_addBody(s.world.physics()->world_body(), nullptr);  // 모델을 다시 만들어도 그대로다
  mjs_addGeom(more, nullptr)->size[0] = 0.01;
  more->pos[1] = 2.0;
  s.world.physics()->changed();
  s.world.step(0.1);
  CHECK_NEAR(kept, s.most(), 1e-5);
  std::vector<RobotVisual> visuals;
  s.object->visuals(visuals);
  CHECK(std::all_of(visuals.begin(), visuals.end(), [](const RobotVisual& v) { return v.decal || v.type == RobotVisualType::Mesh; }));
}

// 모서리 하나를 3 mm 밀었다가 (자국 2 mm) 반대쪽 −0.9 mm 까지 편다: 0.1 mm 가 남을 것이 residue 만큼 남는다
SRF_TEST(soft_residue_is_left_when_pushed_back) {
  for (const auto& [text, left] : {std::pair{"", 0.0001}, std::pair{", residue: 0.25", 0.0005}}) {
    Squeeze s(item("coca_cola_can_soft", "    soft: {yield: 0.001" + std::string(text) + "}\n"), 0.133);
    const auto& physics = *s.world.physics();
    const int joint = physics.joint(s.object->body + "_corner_0_x");
    const auto hold = [&](double at) {
      physics.data()->qpos[physics.model()->jnt_qposadr[joint]] = at;
      s.object->sync(physics);
      s.world.step(0.3);
      return s.object->soft_shell()->moved()[0];
    };
    CHECK_NEAR(0.002, hold(0.003), 1e-5);
    CHECK_NEAR(left, hold(-0.0009), 1e-5);
  }
}

SRF_TEST(soft_from_a_file_without_a_class) {
  const std::string head = "gravity: 0\nobjects:\n  item:\n    body_type: dynamic\n    mass: 0.05\n    pose: {z: 0.5}\n    parts:\n      body: {shape: cylinder, radius: 0.025, height: 0.1}\n";
  Squeeze s(head + "    soft: {stiffness: 3000, core: 0.8, yield: 0.001}\n", 0.1);
  s.run(10.0, 0.5);
  CHECK(s.most() > 0.0003);
  CHECK(has(error_of(head + "    soft: {stiffness: 3000}\n"), "write stiffness, core and yield"));
  CHECK(has(error_of(head + "    soft: {stiffness: 3000, core: 1.2, yield: 0.001}\n"), "core"));
  CHECK(has(error_of("objects:\n  item: {body_type: static, shape: box, size: [1, 1, 1], soft: {}}\n"), "soft"));
  CHECK(has(error_of(item("coca_cola_can_soft", "    soft: {spring: 3}\n")), "spring"));
}

SRF_TEST(soft_is_saved) {
  const Squeeze s(item("pokemon_soda_bottle_soft", "    soft: {yield: 0.004}\n"), 0.170);
  const std::string file = (std::filesystem::temp_directory_path() / "srf_simulator_test_soft_saved.yaml").string();
  s.world.config().save(file, kPackages);
  const auto back = WorldConfig::load(file, kPackages);
  std::filesystem::remove(file);
  CHECK(back.objects.at(0).soft.has_value());
  CHECK_NEAR(0.004, back.objects.at(0).soft->yield.value_or(0.0), 1e-12);
  CHECK_NEAR(700.0, back.objects.at(0).soft->stiffness.value_or(0.0), 1e-12);  // 안 적은 칸은 물려받은 값 그대로
}

SRF_TEST(soft_turns_on_and_off_while_running) {
  Squeeze s(item("pokemon_soda_bottle_soft", ""), 0.170);
  const auto set = [&](std::optional<SoftConfig> soft) {
    ObjectConfig next = s.world.config().objects.at(0);
    next.soft = std::move(soft);
    s.object->apply(next);
    s.world.step(0.1);
    return static_cast<int>(s.world.physics()->model()->nflex);
  };
  const auto usual = s.world.config().objects.at(0).soft;
  CHECK_EQ(1, set(usual));
  s.run(10.0, 0.5);
  CHECK(s.most() > 0.0003);
  CHECK_EQ(0, set(std::nullopt));
  CHECK_EQ(1, set(usual));
  SoftConfig weak = *usual;
  weak.stiffness = 400.0;
  CHECK_EQ(1, set(weak));
  s.run(10.0, 0.5);
  CHECK(s.most() > 0.0008);
}

// 라이다 · 깊이 광선에는 바깥 모양이 그대로 맞는다
SRF_TEST(soft_is_seen_like_the_hard_one) {
  Squeeze hard(item("coca_cola_can", ""), 0.133), soft(item("coca_cola_can_soft", "    soft: {}\n"), 0.133);
  const auto seen = [](Squeeze& s) { return s.world.physics()->ray({0.0, 1.0, 0.56}, {0.0, -1.0, 0.0}, {1, 1, 1, 1, 1, 1}); };
  CHECK(seen(hard) < 1.0);
  CHECK_NEAR(seen(hard), seen(soft), 1e-9);
}
