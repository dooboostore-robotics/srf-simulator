// 접히는 물건 (limp): 적은 것만 접히고, 손보다 넓어도 눌러 닫으면 모여 들리고, 미끄러우면 빠지고, 같은 일을 하면 같은 자리다
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>

#include "lifting_hand.hpp"
#include "srf_simulator/config/object_config.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

namespace {

using namespace srf_simulator;

// 손 (88 mm) 보다 넓은 20 x 16 cm 의 비닐 한 장, 주름 24 mm. yaw: 놓인 방향
ObjectConfig sheet(std::optional<LimpConfig> limp, double yaw = 0.0, double friction = 1.0) {
  ObjectConfig out;
  out.name = "sheet", out.body_type = BodyType::Dynamic, out.limp = limp;
  out.physics.mass = 0.008, out.physics.grip_stiffness = 30000.0, out.physics.grip_friction = friction;
  SolidPart skin, solid;
  skin.shape = SolidShape::Mesh, skin.collides = false;
  skin.mesh = warped(*grid_box(0.10, 0.08, 0.0005, 0.005), [](Vec3f p) { return Vec3f{p[0], p[1], p[2] + 0.012 * (1.0 + std::sin(70.0 * p[0] + 50.0 * p[1]))}; });
  solid.a = 0.10, solid.b = 0.08, solid.height = 0.025, solid.visible = false;
  out.parts = {{"skin", skin}, {"solid", solid}};
  out.pose = {0.01, -0.005, 0.003, 0.0, 0.0, yaw};
  return out;
}

struct Try {
  World world{9.81};
  Solid* object = nullptr;
  std::unique_ptr<LiftingHand> hand;
  explicit Try(const ObjectConfig& config) {
    world.enable_physics();
    object = dynamic_cast<Solid*>(world.add(config));
    hand = std::make_unique<LiftingHand>(world);
    hand->run(0.50, false, 0.2);
  }
  bool pierced() const {
    const auto [left, right] = hand->cores();
    return object->pierced(left[0], left[1]) || object->pierced(right[0], right[1]);
  }
  double lift() {  // 돌려주는 것: 들린 높이 (m)
    hand->run(0.30, false, 0.3), hand->run(0.004, false, 0.8), hand->run(0.004, true, 0.6);
    hand->run(0.25, true, 1.0), hand->run(0.25, true, 0.5);
    return object->z;
  }
};

}  // namespace

SRF_TEST(limp_lump_is_pressed_as_flat_as_what_it_is_made_of) {
  const auto gap = [](double mass) {  // m, 지름 7 cm 뭉치를 다 쥐었을 때 두 손가락 사이
    std::vector<Vec2f> half;
    for (int i = 0; i <= 24; ++i) half.push_back({0.035 * std::sin(3.14159265 * i / 24.0), 0.030 - 0.030 * std::cos(3.14159265 * i / 24.0)});
    ObjectConfig out = sheet(LimpConfig{});
    out.physics.mass = mass, out.pose = {0.0, 0.0, 0.003, 0.0, 0.0, 0.0};
    SolidPart skin, solid;
    skin.shape = SolidShape::Mesh, skin.collides = false, skin.mesh = lathe(half, 48);
    solid.a = solid.b = 0.035, solid.height = 0.06, solid.visible = false;
    out.parts = {{"skin", skin}, {"solid", solid}};
    Try one(out);
    one.hand->run(0.30, false, 0.3), one.hand->run(0.012, false, 0.8), one.hand->run(0.012, true, 0.8);
    const auto [left, right] = one.hand->cores();
    return right[0][1] - left[0][1] - 0.007;
  };
  const double film = gap(0.002), paper = gap(0.02);
  std::printf("7 cm lump in a closed hand: 2 g leaves %.0f mm, 20 g %.0f mm\n", film * 1e3, paper * 1e3);
  CHECK(film < 0.036);
  CHECK(paper > 0.055);
}

SRF_TEST(limp_is_pierced_only_by_a_finger_through_its_pieces) {
  Try one(sheet(LimpConfig{}));  // 주름 24 mm 의 한 장이 바닥에 누웠다
  const auto& at = one.object->pose;
  const auto through = [&](double x, double low, double high) { return one.object->pierced({at.x + x, at.y, low}, {at.x + x, at.y, high}); };
  int crossed = 0;
  for (int i = -8; i <= 8; ++i) crossed += through(0.01 * i, -0.02, 0.08);
  std::printf("%d of 17 upright lines cross the pieces of a sheet\n", crossed);
  CHECK(crossed > 0);
  CHECK(!through(0.0, 0.05, 0.10) && !through(0.15, -0.02, 0.08));  // 위에 떠 있는 것 · 옆에 선 것
}

SRF_TEST(limp_only_when_written) {
  Try hard(sheet(std::nullopt)), limp(sheet(LimpConfig{}));
  CHECK(hard.object->limp_body() == nullptr);
  CHECK(limp.object->limp_body() != nullptr && limp.object->limp_body()->cells() > 20);
  CHECK(!limp.object->limp_body()->loose());  // 손이 멀면 한 몸이다
  CHECK_EQ(hard.world.physics()->model()->nv, limp.world.physics()->model()->nv);
}

// 그려진 만큼 닿는다: 낮은 뭉치도 한 장이 되지 않고, 높은 것도 부풀지 않는다
SRF_TEST(limp_touches_as_high_and_wide_as_it_is_drawn) {
  for (const double height : {0.005, 0.015, 0.025, 0.036, 0.041, 0.043, 0.060, 0.120}) {
    std::vector<Vec2f> half;
    for (int i = 0; i <= 36; ++i) half.push_back({0.035 * std::sin(3.14159265 * i / 36.0), -height / 2 * std::cos(3.14159265 * i / 36.0)});
    SolidPart ball;
    ball.shape = SolidShape::Mesh, ball.mesh = lathe(half, 48), ball.z0 = height / 2;
    const auto [from, to] = LimpBody(LimpConfig{}, {ball}).box();
    std::printf("drawn %.0f mm high, touches %.1f high, %.1f x %.1f wide (70 drawn)\n", height * 1e3, (to[2] - from[2]) * 1e3, (to[0] - from[0]) * 1e3, (to[1] - from[1]) * 1e3);
    CHECK(std::abs(to[2] - from[2] - height) < 0.0015 && std::abs(from[2]) < 0.001);
    CHECK(std::abs(to[0] - from[0] - 0.07) < 0.002 && std::abs(to[1] - from[1] - 0.07) < 0.002);
  }
  std::vector<Vec2f> half;
  for (int i = 0; i <= 36; ++i) half.push_back({0.025 * std::sin(3.14159265 * i / 36.0), -0.016 * std::cos(3.14159265 * i / 36.0)});
  SolidPart creased;  // 구긴 종이처럼 깊게 주름진 뭉치: 평균 두께는 높이의 반도 안 된다
  creased.shape = SolidShape::Mesh, creased.mesh = warped(*lathe(half, 72), [](Vec3f p) { const double k = 1.0 + 0.45 * std::sin(160.0 * p[0] + 1.0) * std::sin(190.0 * p[1] + 120.0 * p[2]); return Vec3f{p[0] * k, p[1] * k, p[2] * k}; });
  double low = 1.0, high = -1.0;
  for (const auto& p : creased.mesh->positions) low = std::min<double>(low, p[2]), high = std::max<double>(high, p[2]);
  const auto [least, most] = LimpBody(LimpConfig{}, {creased}).box();
  std::printf("creased: drawn %.0f mm high, touches %.1f\n", (high - low) * 1e3, (most[2] - least[2]) * 1e3);
  CHECK(std::abs(most[2] - least[2] - (high - low)) < 0.004);
  SolidPart flat;
  flat.shape = SolidShape::Mesh, flat.mesh = grid_box(0.10, 0.08, 0.0005, 0.005);
  const auto [from, to] = LimpBody(LimpConfig{}, {flat}).box();
  CHECK(to[2] - from[2] < 0.0065);  // 펴진 한 장은 얇다
}

SRF_TEST(limp_sheet_wider_than_the_hand_gathers) {
  int lifted = 0, clean = 0;
  for (int k = 0; k < 12; ++k) {
    Try one(sheet(LimpConfig{}, k * 0.5));
    if (one.lift() > 0.12) ++lifted, clean += !one.pierced();
  }
  std::printf("lifted %d of 12, %d of them without a finger through the sheet\n", lifted, clean);
  CHECK(clean >= 2);  // 나머지는 미끄러지거나 뚫린다
  CHECK(Try(sheet(std::nullopt)).lift() < 0.05);              // 단단하면 못 든다
  int slippery = 0;
  for (int k = 0; k < 12; ++k) slippery += Try(sheet(LimpConfig{}, k * 0.5, 0.01)).lift() > 0.12;
  std::printf("lifted %d of 12 at friction 0.01\n", slippery);
  CHECK(slippery <= 3);  // 미끄러우면 빠진다: 조각의 두께에 걸려 들리는 것이 아니다
}

SRF_TEST(limp_crumples_the_same_and_stays_crumpled) {
  double yaw = 0.0;
  while (yaw < 6.0 && Try(sheet(LimpConfig{}, yaw)).lift() < 0.12) yaw += 0.5;  // 들리는 방향
  Try one(sheet(LimpConfig{}, yaw)), two(sheet(LimpConfig{}, yaw));
  const auto before = one.object->limp_body()->box();
  one.lift(), two.lift();
  CHECK(one.object->pose.x == two.object->pose.x && one.object->z == two.object->z);
  const auto after = one.object->limp_body()->box();
  CHECK(after.second[2] - after.first[2] > before.second[2] - before.first[2] + 0.03);  // 접혀서 높아졌다
  std::vector<RobotVisual> drawn;
  one.object->visuals(drawn);
  const auto skin = std::find_if(drawn.begin(), drawn.end(), [](const RobotVisual& visual) { return visual.mesh != nullptr; });
  const auto flat = one.object->config().parts[0].second.mesh;
  CHECK(skin != drawn.end() && skin->mesh != flat && skin->mesh->positions.size() == flat->positions.size());  // 그림도 휘었다
}

SRF_TEST(limp_that_loses_its_mesh_is_refused_and_nothing_old_stays) {
  Try one(sheet(LimpConfig{}));
  auto bare = sheet(LimpConfig{});
  bare.parts.erase(bare.parts.begin());
  bool refused = false;
  try {
    static_cast<void>(one.object->apply(bare));
  } catch (const std::exception&) {
    refused = true;
  }
  CHECK(refused && one.object->limp_body() == nullptr);
  std::vector<RobotVisual> drawn;
  one.object->visuals(drawn);
}

SRF_TEST(limp_is_written_and_read) {
  const std::string mesh = (std::filesystem::temp_directory_path() / "srf_simulator_test_limp.obj").string();
  std::ofstream(mesh) << "v 0 0 0\nv 0.2 0 0\nv 0 0.2 0\nv 0 0 0.02\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";
  const std::string file = (std::filesystem::temp_directory_path() / "srf_simulator_test_limp.yaml").string();
  const std::string meshed = "parts:\n  skin: {shape: mesh, mesh: ./srf_simulator_test_limp.obj}\n  solid: {shape: box, size: [0.1, 0.1, 0.01], visible: false}\n";
  std::ofstream(file) << "body_type: dynamic\nmass: 0.01\n" << meshed << "limp: {stiffness: 0.004}\n";
  const auto paths = with_simulator_package({});
  const auto read = ObjectConfig::load(file, paths);
  CHECK(read.limp && read.limp->stiffness == 0.004 && read.limp->cell == LimpConfig{}.cell);
  const auto refuses = [&](const std::string& text, const std::string& why) {
    std::ofstream(file) << text;
    try {
      static_cast<void>(ObjectConfig::load(file, paths));
    } catch (const std::exception& error) {
      return std::string(error.what()).find(why) != std::string::npos;
    }
    return false;
  };
  CHECK(refuses("body_type: static\n" + meshed + "limp: {}\n", "limp"));
  CHECK(refuses("body_type: dynamic\nmass: 0.01\nshape: box\nsize: [0.1, 0.1, 0.01]\nlimp: {}\n", "mesh"));
  CHECK(refuses("body_type: dynamic\nmass: 0.01\n" + meshed + "limp: {cell: 0.004}\n", "cell"));
}
