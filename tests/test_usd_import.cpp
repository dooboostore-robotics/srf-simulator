// USD 가져오기: 나뉜 파일 · 단위 · 위쪽 축 · 재질 · 무게 · 부딪히는 모양
#ifdef SRF_SIMULATOR_USD
#include <QImage>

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
  fs::path path = fs::weakly_canonical(fs::temp_directory_path()) / "srf_usd_test";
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
    CHECK(back.notes.size() == 1);  // 두 몸 · 관절 하나를 한 몸으로
    const auto object = ObjectConfig::load(back.file, packages);
    CHECK(object.physics.mass && near(*object.physics.mass, 2.5) && near(object.physics.friction.value_or(0), 0.4) && near(object.physics.restitution.value_or(0), 0.1));
    double wide = 0.0, top = 0.0;
    bool wood = false, metal = false;
    for (const auto& [name, part] : object.parts) {
      if (part.shape != SolidShape::Mesh) continue;
      for (const auto& p : part.mesh->positions) wide = std::max(wide, double(p[0])), top = std::max(top, double(p[2]));
      metal = metal || part.surface.metallic > 0.9;
      const QColor middle = QImage(QString::fromStdString(part.surface.texture)).scaled(1, 1, Qt::IgnoreAspectRatio, Qt::SmoothTransformation).pixelColor(0, 0);
      wood = wood || middle.red() > middle.blue() * 3;  // 나무에 입힌 주황
    }
    CHECK(near(wide, 0.2) && near(top, 0.22) && wood && metal);
  }
  std::stringstream text;
  text << std::ifstream(folder.path / "usda/chest/chest.usda").rdbuf();
  for (const char* line : {"PhysicsRevoluteJoint", "float physics:upperLimit = 85.94367", "def Cube \"solid_1\"", "def Cylinder \"solid_2\""}) CHECK(text.str().find(line) != std::string::npos);
}
#endif
