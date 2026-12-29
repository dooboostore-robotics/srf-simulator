// URDF ↔ 물건: 관절의 종류 · 축 · 범위 · 자리가 오가며 그대로이고, 만든 것이 물리에서 돈다
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

#include <unistd.h>

#include "srf_engine/math.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_simulator/robots/urdf_convert.hpp"
#include "srf_simulator/objects/urdf/urdf_object.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;
namespace fs = std::filesystem;

namespace {
struct Folder {
  fs::path path = fs::temp_directory_path() / ("srf_urdf_convert_" + std::to_string(::getpid()));
  Folder() { fs::remove_all(path), fs::create_directories(path); }
  ~Folder() { fs::remove_all(path); }
};
const Paths kPaths = with_simulator_package({});

void same(const ObjectConfig& a, const ObjectConfig& b) {
  CHECK(a.objects.size() == b.objects.size());
  for (const auto& one : a.objects) {
    const auto found = std::find_if(b.objects.begin(), b.objects.end(), [&](const auto& other) { return other.name.size() >= one.name.size() && other.name.compare(other.name.size() - one.name.size(), one.name.size(), one.name) == 0; });
    CHECK(found != b.objects.end());
    if (found == b.objects.end()) continue;
    const auto p = transform_of(one.pose), q = transform_of(found->pose);
    CHECK_NEAR(p.translation.x, q.translation.x, 1e-4), CHECK_NEAR(p.translation.y, q.translation.y, 1e-4), CHECK_NEAR(p.translation.z, q.translation.z, 1e-4);
    CHECK_NEAR(std::fabs(p.rotation.x * q.rotation.x + p.rotation.y * q.rotation.y + p.rotation.z * q.rotation.z + p.rotation.w * q.rotation.w), 1.0, 1e-6);
    CHECK_NEAR(*one.physics.mass, *found->physics.mass, 1e-3);
    CHECK(one.joint && found->joint && one.joint->type == found->joint->type);
    const double length = std::hypot(one.joint->axis[0], one.joint->axis[1], one.joint->axis[2]);
    for (std::size_t i = 0; i < 3; ++i) CHECK_NEAR(one.joint->axis[i] / length, found->joint->axis[i], 1e-4);
    if (one.joint->lower) CHECK_NEAR(*one.joint->lower, *found->joint->lower, 1e-4), CHECK_NEAR(*one.joint->upper, *found->joint->upper, 1e-4);
    CHECK_NEAR(one.joint->damping, found->joint->damping, 1e-4), CHECK_NEAR(one.joint->friction, found->joint->friction, 1e-4);
    same(one, *found);
  }
}
void runs(const ObjectConfig& object) {
  WorldConfig config;
  config.objects = {object};
  World world(config);
  for (int i = 0; i < 100; ++i) world.step(0.01);
  const auto* data = world.physics()->data();
  for (int i = 0; i < world.physics()->model()->nq; ++i) CHECK(std::isfinite(data->qpos[i]) && std::fabs(data->qpos[i]) < 10.0);
}
}  // namespace

SRF_TEST(an_object_goes_to_urdf_and_back) {
  Folder folder;
  for (const char* name : {"drawer_cabinet", "door", "office_chair"}) {
    const auto object = ObjectConfig::load("package://srf_simulator/objects/" + std::string(name) + ".yaml", kPaths);
    const auto out = robots::export_urdf(object, folder.path.string());
    std::string why;
    mjSpec* spec = read_urdf(out.file, why, {});  // 남의 프로그램 (MuJoCo) 도 읽는다
    CHECK(spec != nullptr);
    if (spec != nullptr) mj_deleteSpec(spec);
    CHECK(fs::exists(folder.path / (std::string(name) + "_description") / "package.xml"));
    const auto back = ObjectConfig::load(robots::import_urdf(out.file, folder.path.string(), {}).file, kPaths);
    same(object, back);
    runs(back);
  }
}

SRF_TEST(an_axis_may_point_anywhere) {
  Folder folder;
  const std::string file = (folder.path / "slanted.urdf").string();
  std::ofstream(file) << R"(<robot name="slanted"><link name="world"/><link name="arm"><inertial><mass value="2"/><inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial>
<collision><origin xyz="0.2 0 0" rpy="0.4 0 1.5708"/><geometry><box size="0.3 0.1 0.05"/></geometry></collision></link>
<joint name="j" type="revolute"><parent link="world"/><child link="arm"/><origin xyz="0 0 1" rpy="0.3 0.2 0.1"/><axis xyz="1 1 0.5"/><limit lower="-1" upper="1" effort="1" velocity="1"/><dynamics damping="0.7" friction="0.2"/></joint></robot>)";
  const auto object = ObjectConfig::load(robots::import_urdf(file, folder.path.string(), {}).file, kPaths);
  CHECK(object.body_type == BodyType::Static && object.objects.size() == 1);
  const auto& arm = object.objects.at(0);
  CHECK_NEAR(arm.joint->axis[2] / arm.joint->axis[0], 0.5, 1e-6);
  CHECK_NEAR(arm.joint->damping, 0.7, 1e-6), CHECK_NEAR(*arm.physics.mass, 2.0, 1e-6), CHECK_NEAR(arm.pose.roll, 0.3, 1e-6);
  runs(object);
}

SRF_TEST(the_robots_of_the_library_open_as_objects) {
  Folder folder;
  for (const char* name : {"robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf", "universal_robots/ur_description/urdf/ur5e.urdf", "robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf", "drone_description/urdf/drone.urdf"}) {
    const auto done = robots::import_urdf(robots::robots_directory() + "/" + name, folder.path.string(), kPaths);
    for (const auto& note : done.notes) std::printf("  %s: %s\n", fs::path(name).stem().c_str(), note.c_str());
    runs(ObjectConfig::load(done.file, kPaths));
  }
}

// 두 손이 손가락 메시 하나를 같이 쓰고 한쪽은 뒤집는다: 둘째 손의 것도 뒤집혀야 한다
SRF_TEST(a_mirrored_mesh_stays_mirrored_when_it_is_used_again) {
  Folder folder;
  std::ofstream(folder.path / "finger.obj") << "v 0 1 0\nv 1 1 0\nv 0 2 0\nv 0 1 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";
  std::string urdf = "<robot name=\"hands\"><link name=\"base\"/>";
  for (const char* name : {"a_left", "a_right", "b_left", "b_right"}) {
    const std::string way = std::string(name).find("right") == std::string::npos ? "1" : "-1";
    urdf += "<link name=\"" + std::string(name) + "\"><inertial><mass value=\"1\"/><inertia ixx=\"1\" ixy=\"0\" ixz=\"0\" iyy=\"1\" iyz=\"0\" izz=\"1\"/></inertial><collision><geometry><mesh filename=\"" + (folder.path / "finger.obj").string() +
            "\" scale=\"1 " + way + " 1\"/></geometry></collision></link><joint name=\"" + name + "_joint\" type=\"fixed\"><parent link=\"base\"/><child link=\"" + name + "\"/></joint>";
  }
  std::ofstream(folder.path / "hands.urdf") << urdf << "</robot>";
  std::string why;
  mjSpec* spec = read_urdf((folder.path / "hands.urdf").string(), why);
  CHECK(spec != nullptr);
  if (spec == nullptr) return;
  for (const char* name : {"a_left", "a_right", "b_left", "b_right"}) {
    const mjsGeom* geom = mjs_asGeom(mjs_firstChild(mjs_findBody(spec, name), mjOBJ_GEOM, false));
    const mjsMesh* mesh = mjs_asMesh(mjs_findElement(spec, mjOBJ_MESH, mjs_getString(geom->meshname)));
    CHECK_NEAR(mesh->scale[1], std::string(name).find("right") == std::string::npos ? 1.0 : -1.0, 1e-9);
  }
  mj_deleteSpec(spec);
}
