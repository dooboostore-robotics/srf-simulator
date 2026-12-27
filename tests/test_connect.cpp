// 편집기에서 물건 안의 물건을 잇고 옮긴다 (src/editor/connect): 고친 글이 늘 읽히고, 보이는 자리는 그대로다
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>

#include <unistd.h>

#include "../src/editor/connect.hpp"
#include "srf_engine/math.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;
using namespace srf_simulator::editor;
using srf_engine::math::compose;
namespace fs = std::filesystem;

namespace {
// 이름이 같은 부품의 가운데 (물건 기준, m)
std::optional<srf_engine::msgs::Vector3> middle_of(const ObjectConfig& object, const std::string& part, const srf_engine::msgs::Transform& at = transform_of({})) {
  for (const auto& [name, one] : object.parts) {
    if (name != part) continue;
    const auto p = srf_engine::math::apply(at, srf_engine::msgs::Point{one.x, one.y, one.z0 + one.height / 2.0});
    return srf_engine::msgs::Vector3{p.x, p.y, p.z};
  }
  for (const auto& child : object.objects)
    if (const auto found = middle_of(child, part, compose(at, compose(transform_of(child.pose), child.joint ? motion(*child.joint) : transform_of({}))))) return found;
  return std::nullopt;
}
bool same(const std::optional<srf_engine::msgs::Vector3>& a, const std::optional<srf_engine::msgs::Vector3>& b) { return a && b && std::hypot(a->x - b->x, a->y - b->y, a->z - b->z) < 1e-4; }

struct Bench {
  Documents documents{with_simulator_package({})};
  std::string path;
  explicit Bench(const std::string& text) : path(documents.create((fs::temp_directory_path() / "srf_connect_test.yaml").string(), text)) {}
  [[nodiscard]] ObjectConfig load() const { return ObjectConfig::load(path, documents.packages(), documents.texts()); }
};
constexpr const char* kCabinet =
    "body_type: static\n"
    "parts:\n  body: {shape: box, size: [0.4, 0.4, 0.5]}\n  leaf: {shape: box, size: [0.02, 0.4, 0.5], pose: {x: 0.25, y: 0.1, z: 0.2, yaw: 0.3}}\n"
    "objects:\n  drawer:\n    body_type: dynamic\n    mass: 1.0\n    pose: {z: 0.6, yaw: 0.5}\n    joint: {type: prismatic, axis: [1, 0, 0], limit: {lower: 0, upper: 0.3}, position: 0.1}\n"
    "    parts:\n      floor: {shape: box, size: [0.3, 0.3, 0.02]}\n      knob: {shape: sphere, radius: 0.02, pose: {x: 0.17}}\n";
}  // namespace

SRF_TEST(a_part_taken_off_stays_where_it_was_and_gets_a_joint) {
  Bench bench(kCabinet);
  const std::string before = bench.documents.text(bench.path);
  const auto was = middle_of(bench.load(), "leaf");
  const Keys made = separate(bench.documents, bench.path, {"parts", "leaf"}, JointType::Revolute);
  CHECK(made == (Keys{"objects", "leaf"}));
  const auto object = bench.load();
  CHECK(object.objects.size() == 2 && object.parts.size() == 1);
  const auto& leaf = object.objects[1];
  CHECK(leaf.joint && leaf.joint->type == JointType::Revolute && leaf.body_type == BodyType::Dynamic && leaf.physics.mass);
  CHECK(same(was, middle_of(object, "leaf")));
  bench.documents.undo(bench.path);  // 한 번에 돌아온다
  CHECK(bench.documents.text(bench.path) == before);
}

SRF_TEST(a_joint_changes_its_kind_and_keeps_the_file_readable) {
  Bench bench(kCabinet);
  const Keys drawer{"objects", "drawer"};
  for (const auto type : {JointType::Revolute, JointType::Continuous, JointType::Prismatic, JointType::Fixed, JointType::Revolute}) {
    set_joint(bench.documents, bench.path, drawer, type);
    const auto object = bench.load();
    CHECK(object.objects[0].joint && object.objects[0].joint->type == type);
    CHECK((object.objects[0].body_type == BodyType::Static) == (type == JointType::Fixed));  // 고정된 것에 고정하면 고정이다
  }
  set_joint(bench.documents, bench.path, drawer, std::nullopt);
  CHECK(!bench.load().objects[0].joint);
}

SRF_TEST(a_joint_of_an_inherited_object_drops_what_it_does_not_use) {
  Bench bench("extends: package://srf_simulator/objects/door.yaml\n");
  const std::string leaf = bench.load().objects.at(0).name;
  for (const auto type : {JointType::Continuous, JointType::Fixed, JointType::Prismatic}) {
    set_joint(bench.documents, bench.path, {"objects", leaf}, type);
    CHECK(bench.load().objects[0].joint->type == type);
  }
}

SRF_TEST(what_moves_into_another_object_stays_where_it_was) {
  for (const char* scale : {"", "    scale: 2\n"}) {  // 크기가 다른 물건 사이에서도
    Bench bench(std::string(kCabinet) + scale + "  handle:\n    body_type: dynamic\n    mass: 0.1\n    joint: {type: prismatic, axis: [0, 0, 1], limit: {lower: 0, upper: 0.1}, position: 0.05}\n    pose: {x: 0.3, z: 0.7, roll: 0.2, yaw: 1.0}\n    parts: {bar: {shape: capsule, radius: 0.01, height: 0.1}}\n");
    const auto was = middle_of(bench.load(), "bar"), knob = middle_of(bench.load(), "knob");
    const Keys now = move_into(bench.documents, bench.path, {"objects", "handle"}, {"objects", "drawer"});
    CHECK(now == (Keys{"objects", "drawer", "objects", "handle"}));
    CHECK(same(was, middle_of(bench.load(), "bar")));
    CHECK(std::fabs(*bench.load().objects[0].objects[0].joint->upper - 0.1) < 1e-6);  // 가는 거리도 그대로
    (void)move_into(bench.documents, bench.path, now, {});
    CHECK(same(was, middle_of(bench.load(), "bar")));
    (void)move_into(bench.documents, bench.path, {"objects", "drawer", "parts", "knob"}, {});
    CHECK(same(knob, middle_of(bench.load(), "knob")));
    CHECK_THROWS_AS(move_into(bench.documents, bench.path, {"objects", "drawer"}, {"objects", "drawer"}), std::exception);
  }
}

SRF_TEST(moving_the_joint_alone_leaves_the_shapes) {
  for (const char* path : {"door", "office_chair", "drawer_cabinet"}) {
    Bench bench("extends: package://srf_simulator/objects/" + std::string(path) + ".yaml\n");
    const auto before = bench.load();
    const std::string name = before.objects.at(0).name;
    if (before.objects[0].parts.empty() || before.objects[0].parts[0].first.empty()) continue;
    const std::string part = before.objects[0].parts[0].first;
    ObjectPose pose = before.objects[0].pose;
    pose.x += 0.05, pose.z += 0.1;
    move_origin(bench.documents, bench.path, {"objects", name}, pose);
    const auto after = bench.load();
    CHECK(std::fabs(after.objects[0].pose.x - pose.x) < 1e-4);
    const auto shift = middle_of(after.objects[0], part);  // 안의 값은 반대로 갔다
    CHECK(shift && !same(shift, middle_of(before.objects[0], part)));
    CHECK(same(middle_of(before, part), middle_of(after, part)));
    CHECK(before.objects[0].one_of.size() == after.objects[0].one_of.size());
    for (std::size_t i = 0; i < after.objects[0].one_of.size(); ++i) {  // 다른 모양들도 다 같이
      const auto &a = before.objects[0].one_of[i].parts, &b = after.objects[0].one_of[i].parts;
      CHECK(a.size() == b.size());
      for (std::size_t k = 0; k < std::min(a.size(), b.size()); ++k) CHECK(std::fabs(a[k].second.z0 - b[k].second.z0 - 0.1) < 1e-4);
    }
  }
}

SRF_TEST(collision_shapes_are_fitted_to_a_mesh) {
  Bench bench("body_type: static\nscale: 2\nparts:\n  look: {shape: mesh, mesh: package://srf_simulator/objects/meshes/door/leaf_mesh_5.obj, pose: {x: 0.3, yaw: 0.4}}\n");
  const auto made = add_collision(bench.documents, bench.path, {});
  CHECK(!made.empty());
  const auto object = bench.load();
  CHECK(object.parts.size() == 1 + made.size());
  for (std::size_t i = 1; i < object.parts.size(); ++i) CHECK(object.parts[i].second.collides && !object.parts[i].second.visible);
  // 메시와 같은 데를 덮는다
  double low = 1e9, high = -1e9, left = 1e9, right = -1e9;
  const auto& look = object.parts[0].second;
  for (const auto& p : look.mesh->positions) {
    const double x = look.x + p[0] * std::cos(look.yaw) - p[1] * std::sin(look.yaw);
    low = std::min<double>(low, look.z0 + p[2]), high = std::max<double>(high, look.z0 + p[2]), left = std::min(left, x), right = std::max(right, x);
  }
  double bottom = 1e9, top = -1e9;
  for (std::size_t i = 1; i < object.parts.size(); ++i) {
    const auto& one = object.parts[i].second;
    if (one.pitch == 0.0) bottom = std::min(bottom, one.z0), top = std::max(top, one.z0 + one.height);
    CHECK(one.x > left - 0.01 && one.x < right + 0.01);
  }
  CHECK(std::fabs(bottom - low) < 0.01 && std::fabs(top - high) < 0.01);
}

SRF_TEST(motions_are_put_on_and_taken_off) {
  Bench bench(kCabinet);
  const std::string before = bench.documents.text(bench.path);
  set_animation(bench.documents, bench.path, {"objects", "drawer"}, Motion::Swing);
  const auto drawer = bench.load().objects.at(0);
  CHECK(drawer.animation && drawer.animation->direction == AnimationConfig::Direction::Alternate && std::isinf(drawer.animation->iteration_count));
  CHECK_NEAR(0.3, drawer.animation->value("", 0.0, 1.0), 1e-9);
  bench.documents.undo(bench.path);
  CHECK(bench.documents.text(bench.path) == before);

  Documents documents{with_simulator_package({})};
  const std::string world = documents.create((fs::temp_directory_path() / "srf_motion_test.yaml").string(), "objects:\n  box: {body_type: static, shape: box, size: [0.2, 0.2, 0.2], pose: {x: 1, yaw: 1.5708}}\n");
  const auto load = [&] { return WorldConfig::load(world, documents.packages(), documents.texts()).objects.at(0); };
  set_path(documents, world, {"objects", "box"}, true);
  CHECK(load().path && load().path->points.size() == 2 && load().body_type == BodyType::Dynamic);
  CHECK_NEAR(2.0, load().path->points[0].y, 1e-3);
  set_animation(documents, world, {"objects", "box"}, Motion::Lift);
  CHECK(load().animation && !load().path);
}

SRF_TEST(an_object_written_in_the_world_gets_a_file_of_its_own) {
  const fs::path folder = fs::temp_directory_path() / ("srf_take_out_" + std::to_string(::getpid()));
  Documents documents{with_simulator_package({})};
  const std::string world = documents.create((folder / "world.yaml").string(), "objects:\n  lift: {body_type: dynamic, mass: 20, shape: box, size: [0.6, 0.6, 0.1], texture: package://srf_simulator/textures/wood_4.jpg, pose: {x: 1.5}, animation: {duration: 2, keyframes: {from: {z: 0}, to: {z: 0.6}}}}\n");
  const auto before = WorldConfig::load(world, documents.packages(), documents.texts()).objects.at(0);
  const std::string made = documents.take_out(world, {"objects", "lift"}, (folder / "objects").string());
  CHECK(fs::exists(made) && fs::path(made).filename() == "lift.yaml");
  const srf_engine::Json now = documents.written(world)["objects"]["lift"];
  CHECK(now["extends"].as_string() == "objects/lift.yaml" && !now.contains("shape") && now.contains("animation"));
  const auto after = WorldConfig::load(world, documents.packages(), documents.texts()).objects.at(0);
  CHECK(after.pose == before.pose && after.animation == before.animation && after.parts.at(0).second.a == before.parts.at(0).second.a && after.parts.at(0).second.surface.texture == before.parts.at(0).second.surface.texture);
  documents.undo(world);
  CHECK(documents.written(world)["objects"]["lift"].contains("shape"));
  fs::remove_all(folder);
}
