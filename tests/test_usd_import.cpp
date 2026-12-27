// USD 가져오기: 나뉜 파일 · 단위 · 위쪽 축 · 재질 · 무게 · 부딪히는 모양
#ifdef SRF_SIMULATOR_USD
#include <QImage>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/usd/usd_export.hpp"
#include "srf_simulator/usd/usd_import.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;
namespace fs = std::filesystem;

namespace {
struct Folder {
  fs::path path = fs::weakly_canonical(fs::temp_directory_path()) / ("srf_usd_test_" + std::to_string(::getpid()));
  Folder() { fs::remove_all(path), fs::create_directories(path / "parts" / "pictures"); }
  ~Folder() { fs::remove_all(path); }
  std::string write(const std::string& name, const std::string& text) const {
    std::ofstream(path / name) << text;
    return (path / name).string();
  }
};
bool near(double a, double b, double by = 1e-4) { return std::abs(a - b) < by; }
}  // namespace

SRF_TEST(usd_in_pieces_becomes_an_object_of_ours) {
  Folder folder;
  QImage red(8, 8, QImage::Format_RGB888);
  red.fill(Qt::red);
  CHECK(red.save(QString::fromStdString((folder.path / "parts/pictures/red.png").string())));
  // 위가 열린 통: cm, y 가 위, 바닥 40 × 30, 높이 50. 두께 없는 다섯 면. 그림의 경로는 조각 파일이 기준이다
  folder.write("parts/bin.usda", R"(#usda 1.0
(defaultPrim = "Bin")
def Xform "Bin" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
  float physics:mass = 0.35
  def Mesh "shell" (prepend apiSchemas = ["PhysicsCollisionAPI", "MaterialBindingAPI"]) {
    point3f[] points = [(0,0,0), (40,0,0), (40,0,30), (0,0,30), (0,50,0), (40,50,0), (40,50,30), (0,50,30)]
    int[] faceVertexCounts = [4, 4, 4, 4, 4]
    int[] faceVertexIndices = [0,1,2,3, 0,4,5,1, 1,5,6,2, 2,6,7,3, 3,7,4,0]
    texCoord2f[] primvars:st = [(0,0), (1,0), (1,1), (0,1), (0,0), (1,0), (1,1), (0,1)] (interpolation = "vertex")
    rel material:binding = </Bin/Red>
    rel material:binding:physics = </Bin/Rubber>
  }
  def Mesh "guide" { uniform token purpose = "guide"
    point3f[] points = [(0,0,0), (900,0,0), (0,900,0)]
    int[] faceVertexCounts = [3]
    int[] faceVertexIndices = [0,1,2]
  }
  def Material "Red" {
    token outputs:surface.connect = </Bin/Red/Surface.outputs:surface>
    def Shader "Surface" { uniform token info:id = "UsdPreviewSurface"
      color3f inputs:diffuseColor.connect = </Bin/Red/Picture.outputs:rgb>
      float inputs:roughness = 0.7
      token outputs:surface
    }
    def Shader "Picture" { uniform token info:id = "UsdUVTexture"
      asset inputs:file = @./pictures/red.png@
      float2 inputs:st.connect = </Bin/Red/Where.outputs:result>
      float3 outputs:rgb
    }
    def Shader "Where" { uniform token info:id = "UsdPrimvarReader_float2"
      string inputs:varname = "st"
      float2 outputs:result
    }
  }
  def Material "Rubber" (prepend apiSchemas = ["PhysicsMaterialAPI"]) { float physics:dynamicFriction = 0.8
    float physics:restitution = 0.3
  }
}
)");
  const std::string root = folder.write("my bin.usda", "#usda 1.0\n(defaultPrim = \"World\"\nmetersPerUnit = 0.01\nupAxis = \"Y\")\ndef Xform \"World\" (prepend payload = @./parts/bin.usda@) {}\n");
  const std::string mine = (folder.path / "mine").string();
  const auto done = import_usd(root, mine);
  CHECK(done.notes.empty());
  CHECK(fs::path(done.file) == fs::path(mine) / "my_bin" / "my_bin.yaml");
  const auto object = ObjectConfig::load(done.file, with_simulator_package({}));
  CHECK(object.physics.mass && near(*object.physics.mass, 0.35));
  CHECK(object.physics.friction && near(*object.physics.friction, 0.8));
  CHECK(object.physics.restitution && near(*object.physics.restitution, 0.3));
  // 크기 0.4 × 0.3 × 0.5 m, 밑면 가운데가 원점, 속은 비어 있다
  double top = 0.0, wide = 0.0, inside = 0.0;
  int solids = 0;
  for (const auto& [name, part] : object.parts) {
    if (part.shape == SolidShape::Mesh) {
      CHECK(!part.surface.texture.empty() && part.surface.roughness && near(*part.surface.roughness, 0.7));
      for (const auto& p : part.mesh->positions) top = std::max(top, double(p[2])), wide = std::max(wide, std::abs(double(p[0]))), CHECK(p[2] > -1e-5F);
      continue;
    }
    ++solids;
    CHECK(part.shape == SolidShape::Box && !part.visible);
    if (std::abs(part.x) < part.a && std::abs(part.y) < part.b) inside = std::max(inside, part.z0 + part.height);  // 가운데에 있는 것은 바닥뿐
  }
  CHECK(near(top, 0.5) && near(wide, 0.2));
  CHECK(solids == 5 && inside < 0.05);
  CHECK(fs::path(import_usd(root, mine).file).stem() == "my_bin_2");  // 고쳐 둔 것을 덮지 않는다
}

SRF_TEST(usd_shapes_get_one_collision_shape_and_a_guessed_mass) {
  Folder folder;
  const auto done = import_usd(folder.write("can.usda", "#usda 1.0\n(metersPerUnit = 1\nupAxis = \"Z\")\ndef Cylinder \"can\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\"]) { double radius = 0.03\ndouble height = 0.12\nuniform token axis = \"X\"\n}\n"), (folder.path / "mine").string());
  const auto object = ObjectConfig::load(done.file, with_simulator_package({}));
  CHECK(done.notes.size() == 1 && object.parts.size() == 2);
  CHECK(object.physics.mass && near(*object.physics.mass, 0.339, 0.04));  // 물의 무게
  const auto& solid = object.parts[0].second.shape == SolidShape::Mesh ? object.parts[1].second : object.parts[0].second;
  CHECK(solid.shape == SolidShape::Cylinder && near(solid.a, 0.03, 1e-3) && near(solid.height, 0.12) && near(solid.pitch, 1.5708));
}

SRF_TEST(a_broken_usd_leaves_nothing_behind) {
  Folder folder;
  const std::string mine = (folder.path / "mine").string();
  CHECK_THROWS_AS(import_usd(folder.write("a.usd", "not a usd file"), mine), std::exception);
  CHECK_THROWS_AS(import_usd(folder.write("b.usda", "#usda 1.0\ndef Mesh \"m\" { point3f[] points = [(0,0,0)]\nint[] faceVertexCounts = [3]\nint[] faceVertexIndices = [0, 1, 9]\n}\n"), mine), std::exception);
  CHECK(!fs::exists(fs::path(mine) / "a") && !fs::exists(fs::path(mine) / "b"));
}

SRF_TEST(a_metallic_map_goes_out_and_comes_back) {
  Folder folder;
  const Packages packages = with_simulator_package({});
  QImage skin(8, 8, QImage::Format_RGB888), metal(8, 8, QImage::Format_RGB888);
  skin.fill(QColor(200, 90, 60)), metal.fill(Qt::white);
  for (int y = 0; y < 8; ++y) for (int x = 0; x < 4; ++x) metal.setPixelColor(x, y, Qt::black);
  CHECK(skin.save(QString::fromStdString((folder.path / "skin.png").string())) && metal.save(QString::fromStdString((folder.path / "skin_metallic.png").string())));
  WorldConfig world;
  world.objects.push_back(ObjectConfig::load(folder.write("tin.yaml", "body_type: static\nparts:\n  a: {shape: box, size: [0.2, 0.2, 0.2], texture: skin.png}\n"), packages));
  const auto back = ObjectConfig::load(import_usd(export_usd(world, (folder.path / "tin.usdz").string()).file, (folder.path / "mine").string()).file, packages);
  int seen = 0;
  for (const auto& [name, part] : back.parts) {
    if (part.surface.texture.empty()) continue;
    const fs::path file(part.surface.texture);
    const QImage map(QString::fromStdString((file.parent_path() / (file.stem().string() + "_metallic.png")).string()));
    CHECK(!part.surface.metallic && map.width() == 8 && qRed(map.pixel(1, 4)) < 3 && qRed(map.pixel(6, 4)) > 252);
    ++seen;
  }
  CHECK(seen > 0);
}

SRF_TEST(an_object_comes_back_from_every_kind_of_usd) {
  Folder folder;
  const Packages packages = with_simulator_package({});
  const std::string file = folder.write("chest.yaml", R"(body_type: dynamic
mass: 2.0
friction: 0.4
restitution: 0.1
parts:
  box: {shape: box, size: [0.4, 0.3, 0.2], color: [0.8, 0.4, 0.2], texture: package://srf_simulator/textures/wood.jpg, texture_size: 0.5}
  rod: {shape: cylinder, radius: 0.02, height: 0.3, color: [0.5, 0.5, 0.5], metallic: 1.0, pose: {pitch: 1.5707963}}
objects:
  lid:
    body_type: dynamic
    mass: 0.5
    shape: box
    size: [0.4, 0.3, 0.02]
    pose: {z: 0.2}
    joint: {type: revolute, axis: [0, 1, 0], limit: {lower: 0.0, upper: 1.5}}
)");
  WorldConfig config;
  config.objects.push_back(ObjectConfig::load(file, packages));
  for (const char* kind : {"usda", "usd", "usdc", "usdz"}) {
    const auto out = export_usd(config, (folder.path / kind / ("chest." + std::string(kind))).string());
    CHECK(out.notes.empty());
    const bool one = std::string(kind) == "usdz";  // 나머지는 그림과 함께 제 폴더에
    CHECK(fs::path(out.file) == folder.path / kind / (one ? "" : "chest") / ("chest." + std::string(kind)));
    CHECK(fs::exists(fs::path(out.file).parent_path() / "textures") != one);
    const auto back = import_usd(out.file, (folder.path / "back" / kind).string());
    CHECK(back.notes.empty());
    const auto object = ObjectConfig::load(back.file, packages);
    CHECK(object.physics.mass && near(*object.physics.mass, 2.0) && near(object.physics.friction.value_or(0), 0.4) && near(object.physics.restitution.value_or(0), 0.1));
    CHECK(object.objects.size() == 1);
    const ObjectConfig& lid = object.objects.front();
    CHECK(near(*lid.physics.mass, 0.5) && near(lid.pose.z, 0.2) && lid.joint && lid.joint->type == JointType::Revolute && near(lid.joint->axis[1], 1.0) && near(*lid.joint->lower, 0.0) && near(*lid.joint->upper, 1.5));
    double wide = 0.0, top = 0.0;
    bool wood = false, metal = false;
    for (const auto& [name, part] : object.parts) {
      if (part.shape != SolidShape::Mesh) continue;
      for (const auto& p : part.mesh->positions) wide = std::max(wide, double(p[0])), top = std::max(top, double(p[2]));
      metal = metal || part.surface.metallic > 0.9;
      const QColor middle = QImage(QString::fromStdString(part.surface.texture)).scaled(1, 1, Qt::IgnoreAspectRatio, Qt::SmoothTransformation).pixelColor(0, 0);
      wood = wood || middle.red() > middle.blue() * 3;  // 나무에 입힌 주황
    }
    CHECK(near(wide, 0.2) && near(top, 0.2) && wood && metal);
  }
  std::stringstream text;
  text << std::ifstream(folder.path / "usda/chest/chest.usda").rdbuf();
  for (const char* line : {"PhysicsRevoluteJoint", "float physics:upperLimit = 85.94367", "def Cube \"solid_1\"", "def Cylinder \"solid_2\""}) CHECK(text.str().find(line) != std::string::npos);
}

SRF_TEST(joints_of_a_usd_stay_joints) {
  Folder folder;
  const auto cube = [](const std::string& name, const std::string& at, const std::string& size, const std::string& more = "", const std::string& mass = "1") {
    return "def Xform \"" + name + "\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"PhysicsMassAPI\"]) {\nfloat physics:mass = " + mass + "\ndouble3 xformOp:translate = " + at + "\n" + more + "uniform token[] xformOpOrder = [\"xformOp:translate\"" +
           (more.empty() ? "" : ", \"xformOp:rotateY\"") + "]\ndef Cube \"c\" (prepend apiSchemas = [\"PhysicsCollisionAPI\"]) {\ndouble size = 1\nfloat3 xformOp:scale = " + size + "\nuniform token[] xformOpOrder = [\"xformOp:scale\"]\n}\n}\n";
  };
  const auto joint = [](const std::string& type, const std::string& name, const std::string& a, const std::string& b, const std::string& more) {
    return "def Physics" + type + "Joint \"" + name + "\" (prepend apiSchemas = [\"PhysicsDriveAPI:angular\"]) {\n" + (a.empty() ? "" : "rel physics:body0 = </w/" + a + ">\n") + "rel physics:body1 = </w/" + b + ">\n" + more + "\n}\n";
  };
  // cm, y 가 위: 바닥에 굳은 기둥 — 문 (y 축으로 30° 열려 있다, 한계 0 ~ 90°) — 문에 굳게 붙은 손잡이. 서랍은 5 cm 나와 있다. 공은 공 관절 (우리에게 없다). 상자는 따로 논다
  const std::string file = folder.write("cell.usda", "#usda 1.0\n(defaultPrim = \"w\"\nmetersPerUnit = 0.01\nupAxis = \"Y\")\ndef Xform \"w\" {\n" + cube("post", "(0, 50, 0)", "(10, 100, 10)") + cube("door", "(0, 50, 0)", "(4, 60, 20)", "float xformOp:rotateY = 30\n", "7") +
      cube("handle", "(0, 50, 5)", "(2, 2, 2)", "", "0.5") + cube("drawer", "(5, 80, 0)", "(20, 10, 20)", "", "2") + cube("ball", "(0, 105, 0)", "(10, 10, 10)", "", "3") + cube("loose", "(100, 5, 0)", "(10, 10, 10)", "", "4") +
      joint("Fixed", "j0", "", "post", "point3f physics:localPos0 = (0, 50, 0)") +
      joint("Revolute", "j1", "post", "door", "uniform token physics:axis = \"Y\"\nfloat physics:lowerLimit = 0\nfloat physics:upperLimit = 90\npoint3f physics:localPos0 = (0, -10, 0)\npoint3f physics:localPos1 = (0, -10, 0)\nfloat drive:angular:physics:damping = 100") +
      joint("Fixed", "j2", "door", "handle", "") + joint("Prismatic", "j3", "post", "drawer", "uniform token physics:axis = \"X\"\nfloat physics:lowerLimit = 0\nfloat physics:upperLimit = 30\npoint3f physics:localPos0 = (0, 30, 0)") +
      joint("Spherical", "j4", "post", "ball", "") + joint("Revolute", "j5", "drawer", "door", "uniform token physics:axis = \"Y\"") + "}\n");
  const auto done = import_usd(file, (folder.path / "mine").string());
  CHECK(done.notes.size() == 2);  // 굳힌 공 관절 하나, 뺀 고리 하나
  WorldConfig config;
  config.objects.push_back(ObjectConfig::load(done.file, with_simulator_package({})));
  const ObjectConfig& cell = config.objects.front();
  CHECK(cell.body_type == BodyType::Static && cell.objects.size() == 3);
  const auto of = [&](const std::string& name) -> const ObjectConfig& { return *std::find_if(cell.objects.begin(), cell.objects.end(), [&](const auto& one) { return one.name.ends_with(name); }); };
  const ObjectConfig &door = of("door"), &drawer = of("drawer"), &loose = of("loose");
  constexpr double kDegree = 0.017453292;
  CHECK(near(*door.physics.mass, 7.5) && door.joint->type == JointType::Revolute && near(door.joint->position, 30 * kDegree) && near(*door.joint->upper, 90 * kDegree) && near(door.pose.z, 0.4) && near(door.joint->axis[1], 1.0));
  CHECK(near(door.joint->damping, 100 * 1e-4 / kDegree, 1e-3));
  CHECK(near(*drawer.physics.mass, 2.0) && drawer.joint->type == JointType::Prismatic && near(drawer.joint->position, 0.05) && near(*drawer.joint->upper, 0.3) && near(drawer.pose.z, 0.8));
  CHECK(!loose.joint && near(*loose.physics.mass, 4.0));
  World world(config);  // 손잡이까지 제자리에 놓인다: 다시 내보내 읽어도 같다
  world.step(0.002);
  const auto again = ObjectConfig::load(import_usd(export_usd(config, (folder.path / "again.usdz").string()).file, (folder.path / "mine").string()).file, with_simulator_package({}));
  const auto& twice = *std::find_if(again.objects.begin(), again.objects.end(), [](const auto& one) { return one.name.ends_with("door"); });
  CHECK(near(twice.joint->position, 30 * kDegree, 1e-3) && near(twice.pose.x - again.objects.front().pose.x, door.pose.x - cell.objects.front().pose.x, 1e-3) && near(twice.pose.z, 0.4, 1e-3));
}

SRF_TEST(a_urdf_goes_out_with_its_joints_and_comes_back) {
  Folder folder;
  const Packages packages = with_simulator_package({});
  // 고정된 받침 — 팔 (무거운 끝) — 미끄러지는 손. 손끝 link 는 굳게 붙어 있다
  folder.write("arm.urdf", R"(<robot name="arm">
<link name="base"><visual><geometry><box size="0.2 0.2 0.1"/></geometry></visual><collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision><inertial><mass value="5"/><inertia ixx="0.02" iyy="0.02" izz="0.03" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="upper"><visual><origin xyz="0.2 0 0" rpy="0 1.5707963 0"/><geometry><cylinder radius="0.02" length="0.4"/></geometry></visual><collision><origin xyz="0.2 0 0" rpy="0 1.5707963 0"/><geometry><cylinder radius="0.02" length="0.4"/></geometry></collision><inertial><origin xyz="0.2 0 0"/><mass value="1"/><inertia ixx="0.0002" iyy="0.0134" izz="0.0134" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="hand"><visual><geometry><box size="0.05 0.05 0.05"/></geometry></visual><inertial><mass value="0.3"/><inertia ixx="0.0002" iyy="0.0002" izz="0.0002" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="tip"><inertial><mass value="0.1"/><inertia ixx="0.0001" iyy="0.0001" izz="0.0001" ixy="0" ixz="0" iyz="0"/></inertial></link>
<joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/><origin xyz="0 0 0.2"/><axis xyz="0 1 0"/><limit lower="-1" upper="1.2" effort="10" velocity="1"/><dynamics damping="0.3"/></joint>
<joint name="slide" type="prismatic"><parent link="upper"/><child link="hand"/><origin xyz="0.4 0 0"/><axis xyz="1 0 0"/><limit lower="0" upper="0.1" effort="10" velocity="1"/></joint>
<joint name="end" type="fixed"><parent link="hand"/><child link="tip"/><origin xyz="0.05 0 0"/></joint>
</robot>)");
  WorldConfig config;
  config.objects.push_back(ObjectConfig::load(folder.write("arm.yaml", "body_type: static\nurdf: arm.urdf\n"), packages));
  const auto out = export_usd(config, (folder.path / "arm.usdz").string());
  CHECK(out.notes.empty());
  const auto back = import_usd(out.file, (folder.path / "mine").string());
  CHECK(back.notes.empty());
  const auto arm = ObjectConfig::load(back.file, packages);
  CHECK(arm.body_type == BodyType::Static && arm.objects.size() == 1);
  const ObjectConfig& upper = arm.objects.front();
  CHECK(upper.name == "upper" && near(*upper.physics.mass, 1.0) && near(*upper.joint->lower, -1.0) && near(*upper.joint->upper, 1.2) && near(upper.joint->damping, 0.3) && near(upper.joint->axis[1], 1.0) && near(upper.pose.z, 0.25));
  CHECK(upper.objects.size() == 1);
  const ObjectConfig& hand = upper.objects.front();
  CHECK(near(*hand.physics.mass, 0.4) && hand.joint->type == JointType::Prismatic && near(*hand.joint->upper, 0.1) && near(hand.pose.x, 0.4));
}
#endif
