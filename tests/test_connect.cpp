// 편집기에서 물건 안의 물건을 잇고 옮긴다 (src/editor/connect): 고친 글이 늘 읽히고, 보이는 자리는 그대로다
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>

#include <unistd.h>

#include "../src/editor/connect.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/util/yaml.hpp"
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
  [[nodiscard]] ObjectConfig load() const { return ObjectConfig::load(path, documents.paths(), documents.texts()); }
};
constexpr const char* kCabinet =
    "body_type: static\n"
    "parts:\n  body: {shape: box, size: [0.4, 0.4, 0.5]}\n  leaf: {shape: box, size: [0.02, 0.4, 0.5], pose: {x: 0.25, y: 0.1, z: 0.2, yaw: 0.3}}\n"
    "objects:\n  drawer:\n    body_type: dynamic\n    mass: 1.0\n    pose: {z: 0.6, yaw: 0.5}\n    joint: {type: prismatic, axis: [1, 0, 0], limit: {lower: 0, upper: 0.3}, position: 0.1}\n"
    "    parts:\n      floor: {shape: box, size: [0.3, 0.3, 0.02]}\n      knob: {shape: sphere, radius: 0.02, pose: {x: 0.17}}\n";
}  // namespace

// 다른 모양 (one_of) 이 스스로 적은 부품은 옮기지 않는다: 그 모양의 칸이 갈 데를 잃는다
SRF_TEST(a_part_that_a_shape_changes_is_not_taken_off) {
  const std::string shapes = "one_of: {shape_2: {parts: {leaf: {color: [1, 0, 0]}}}}\n";
  Bench bench(kCabinet + shapes);
  CHECK_THROWS_AS(separate(bench.documents, bench.path, {"parts", "leaf"}, JointType::Revolute), std::exception);
  CHECK(bench.documents.text(bench.path) == kCabinet + shapes);
}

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
  const auto load = [&] { return WorldConfig::load(world, documents.paths(), documents.texts()).objects.at(0); };
  set_path(documents, world, {"objects", "box"}, true);
  CHECK(load().path && load().path->points.size() == 2 && load().body_type == BodyType::Dynamic);
  CHECK_NEAR(2.0, load().path->points[0].y, 1e-3);
  set_animation(documents, world, {"objects", "box"}, Motion::Lift);
  CHECK(load().animation && !load().path);
  set_animation(documents, world, {"objects", "box"}, Motion::Blank);  // 앞의 것이 섞이지 않는다
  CHECK(load().animation->keyframes.size() == 1 && load().animation->direction == AnimationConfig::Direction::Normal);

  // 모양 하나에만, 물려받은 움직임을 갈아치운다. 무게 · 관절은 물건의 것이다
  const std::string shapes = documents.create((fs::temp_directory_path() / "srf_shape_motion_test.yaml").string(),
                                              "body_type: static\nparts: {body: {shape: box, size: [0.2, 0.2, 0.2]}}\none_of: {shape_2: {}, shape_3: {animation: null}}\n");
  set_animation(documents, shapes, {}, Motion::Lift);
  set_animation(documents, shapes, {"one_of", "shape_2"}, Motion::Spin);
  const auto object = ObjectConfig::load(shapes, documents.paths(), documents.texts());
  CHECK(object.body_type == BodyType::Dynamic && object.physics.mass);
  CHECK_NEAR(0.3, object.animation->value("z", 0.0, 1.0), 1e-9);
  CHECK_NEAR(0.0, object.one_of[0].animation->value("z", 0.0, 1.0), 1e-9);
  CHECK_NEAR(6.2832, object.one_of[0].animation->value("yaw", 0.0, 1.0), 1e-9);
  CHECK(object.one_of[0].animation->direction == AnimationConfig::Direction::Normal && !object.one_of[1].animation);
}

SRF_TEST(an_object_written_in_the_world_gets_a_file_of_its_own) {
  const fs::path folder = fs::temp_directory_path() / ("srf_take_out_" + std::to_string(::getpid()));
  Documents documents{with_simulator_package({})};
  const std::string world = documents.create((folder / "world.yaml").string(), "objects:\n  lift: {body_type: dynamic, mass: 20, shape: box, size: [0.6, 0.6, 0.1], texture: package://srf_simulator/textures/wood_4.jpg, pose: {x: 1.5}, animation: {duration: 2, keyframes: {from: {z: 0}, to: {z: 0.6}}}}\n");
  const auto before = WorldConfig::load(world, documents.paths(), documents.texts()).objects.at(0);
  const std::string made = documents.take_out(world, {"objects", "lift"}, (folder / "objects").string());
  CHECK(fs::exists(made) && fs::path(made).filename() == "lift.yaml");
  const srf_engine::Json now = documents.written(world)["objects"]["lift"];
  CHECK(now["extends"].as_string() == "./objects/lift.yaml" && !now.contains("shape") && now.contains("animation"));
  const auto after = WorldConfig::load(world, documents.paths(), documents.texts()).objects.at(0);
  CHECK(after.pose == before.pose && after.animation == before.animation && after.parts.at(0).second.a == before.parts.at(0).second.a && after.parts.at(0).second.surface.texture == before.parts.at(0).second.surface.texture);
  documents.undo(world);
  CHECK(documents.written(world)["objects"]["lift"].contains("shape"));
  fs::remove_all(folder);
}

// 다른 모양 (one_of) 은 물건 자신의 모양을 물려받는다: 고친 칸만 적히고, 빼고, 되돌린다
SRF_TEST(a_shape_inherits_from_the_object_and_writes_only_what_differs) {
  Bench bench("body_type: dynamic\nmass: 1\nparts:\n  body: {shape: box, size: [0.2, 0.2, 0.3], color: [1, 0, 0]}\n  cap: {shape: cylinder, radius: 0.05, height: 0.02, pose: {z: 0.3}}\n");
  Documents& documents = bench.documents;
  const std::string& path = bench.path;
  documents.set(path, {"one_of", "shape_2"}, srf_engine::Json::object());
  CHECK(bench.load().one_of.size() == 1 && bench.load().one_of[0].parts.size() == 2);  // 아직 똑같다
  const Keys body{"one_of", "shape_2", "parts", "body"}, cap{"one_of", "shape_2", "parts", "cap"};
  CHECK(documents.shown(path, body)["size"].as_array()[2].as_double() == 0.3 && documents.inherited(path, body));

  documents.set(path, {"one_of", "shape_2", "parts", "body", "pose", "yaw"}, srf_engine::Json(0.5));
  CHECK(documents.written(path)["one_of"]["shape_2"]["parts"]["body"].as_object().size() == 1);
  CHECK(bench.load().one_of[0].parts[0].second.yaw == 0.5 && bench.load().parts[0].second.yaw == 0.0);

  documents.remove(path, cap);  // 물건에는 있으니 null 로
  CHECK(documents.shown(path, cap).is_null() && bench.load().one_of[0].parts.size() == 1 && bench.load().parts.size() == 2);
  documents.forget(path, cap);
  CHECK(bench.load().one_of[0].parts.size() == 2);

  documents.set(path, {"one_of", "shape_2", "parts", "knob"}, srf_engine::yaml::parse("v: {shape: sphere, radius: 0.02}")["v"]);  // 이 모양에만 있다
  CHECK(!documents.inherited(path, {"one_of", "shape_2", "parts", "knob"}));
  documents.remove(path, {"one_of", "shape_2", "parts", "knob"});
  CHECK(!documents.written(path)["one_of"]["shape_2"]["parts"].contains("knob"));

  documents.remove(path, {"one_of", "shape_2", "parts", "body", "size"});  // 상자를 공으로: 크기 칸은 물려받은 것도 빠진다
  documents.set(path, {"one_of", "shape_2", "parts", "body", "shape"}, srf_engine::Json("sphere"));
  documents.set(path, {"one_of", "shape_2", "parts", "body", "radius"}, srf_engine::Json(0.1));
  CHECK(bench.load().one_of[0].parts[0].second.shape == SolidShape::Sphere && bench.load().parts[0].second.shape == SolidShape::Box);

  const auto object = documents.effective(path);
  CHECK(Documents::shape_of(object, 0).empty() && Documents::shape_of(object, 1) == "shape_2" && Documents::shape_of(object, 2).empty() && Documents::shape_of(object, 5) == "shape_2");
  documents.remove(path, {"one_of", "shape_2"});
  CHECK(bench.load().one_of.empty());
}

// 모양 (one_of) 하나에서만 안의 물건을 고친다: 움직임 · 관절 · 떼기. 원본과 다른 모양은 그대로
SRF_TEST(the_things_inside_are_edited_for_one_shape) {
  Documents documents{with_simulator_package({})};
  const std::string path = documents.create((fs::temp_directory_path() / "srf_inside_test.yaml").string(),
                                            "body_type: static\nparts: {shell: {shape: box, size: [0.5, 0.5, 0.5]}, knob: {shape: sphere, radius: 0.03, pose: {x: 0.3, z: 0.2}}}\n"
                                            "objects: {drawer: {body_type: dynamic, mass: 1, shape: box, size: [0.4, 0.4, 0.1], pose: {z: 0.6}, joint: {type: prismatic, axis: [1, 0, 0], limit: {lower: 0, upper: 0.3}}}}\n"
                                            "one_of: {shape_2: {}, shape_3: {}}\n");
  const auto load = [&] { return ObjectConfig::load(path, documents.paths(), documents.texts()); };
  const Keys drawer{"one_of", "shape_2", "objects", "drawer"};
  CHECK(documents.shown(path, drawer)["mass"].as_double() == 1.0);  // 물려받은 것이 보인다
  set_animation(documents, path, drawer, Motion::Swing);
  CHECK(!load().objects[0].animation && load().inside(1)[0].animation && !load().inside(2)[0].animation);
  set_joint(documents, path, drawer, JointType::Revolute);
  CHECK(load().inside(1)[0].joint->type == JointType::Revolute && load().inside(2)[0].joint->type == JointType::Prismatic);
  const Keys knob = separate(documents, path, {"one_of", "shape_2", "parts", "knob"}, JointType::Continuous);
  CHECK((knob == Keys{"one_of", "shape_2", "objects", "knob"}));
  CHECK(load().parts.size() == 2 && load().objects.size() == 1 && load().one_of[0].parts.size() == 1 && load().inside(1).size() == 2);
  CHECK_NEAR(0.3, load().inside(1)[1].pose.x, 1e-9);
  documents.remove(path, drawer);
  CHECK(load().inside(1).size() == 1 && load().inside(2).size() == 1);
}
