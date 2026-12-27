// 편집기의 문서 (src/editor/documents): 고치기 · 되돌리기 · 저장 · 다른 이름으로 저장
#include <filesystem>
#include <fstream>

#include <unistd.h>
#include <sstream>

#include "../src/editor/documents.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;
using editor::Documents;
using srf_engine::Json;
namespace fs = std::filesystem;

namespace {
struct Folder {
  fs::path path = fs::weakly_canonical(fs::temp_directory_path()) / ("srf_editor_test_" + std::to_string(::getpid()));
  Folder() { fs::remove_all(path), fs::create_directories(path); }
  ~Folder() { fs::remove_all(path); }
  std::string write(const std::string& name, const std::string& text) const {
    std::ofstream(path / name) << text;
    return (path / name).string();
  }
};
std::string read(const std::string& path) {
  std::stringstream text;
  text << std::ifstream(path).rdbuf();
  return text.str();
}
}  // namespace

SRF_TEST(an_edit_keeps_the_rest_of_the_file_and_can_be_undone) {
  Folder folder;
  const std::string text = "# 내 상자\nbody_type: dynamic\nmass: 2.0  # kg\nparts:\n  body: {shape: box, size: [0.2, 0.2, 0.2]}\n";
  Documents documents(with_simulator_package({}));
  const std::string box = documents.open(folder.write("box.yaml", text));
  CHECK(!documents.modified(box));

  documents.set(box, {"mass"}, Json(3.0));
  CHECK(documents.modified(box));
  CHECK(documents.text(box).find("# 내 상자") != std::string::npos && documents.text(box).find("# kg") != std::string::npos);
  CHECK(read(box) == text);  // 저장하기 전에는 파일이 그대로다
  // 아직 저장하지 않은 것이 그 파일을 쓰는 월드에 보인다
  const std::string world = documents.open(folder.write("world.yaml", "objects:\n  a: {extends: ./box.yaml, pose: {x: 1.0}}\n"));
  CHECK(WorldConfig::load(world, documents.paths(), documents.texts()).objects[0].physics.mass == 3.0);
  CHECK(documents.effective(world)["objects"]["a"]["mass"].as_double() == 3.0);

  documents.undo(box);
  CHECK(documents.text(box) == text && !documents.modified(box));
  documents.redo(box);
  documents.save(box);
  CHECK(read(box) == documents.text(box) && !documents.modified(box));
}

SRF_TEST(removing_what_was_inherited_writes_null) {
  Folder folder;
  folder.write("base.yaml", "parts:\n  body: {shape: box, size: [0.2, 0.2, 0.2]}\n  knob: {shape: sphere, radius: 0.02}\n");
  Documents documents(with_simulator_package({}));
  const std::string mine = documents.open(folder.write("mine.yaml", "extends: ./base.yaml\nbody_type: static\nmass: 1.0\n"));
  documents.remove(mine, {"parts", "knob"});
  documents.remove(mine, {"mass"});
  CHECK(!documents.written(mine).contains("mass"));
  CHECK(ObjectConfig::load(mine, documents.paths(), documents.texts()).parts.size() == 1);
}

SRF_TEST(a_file_of_the_library_is_saved_under_another_name_only) {
  Folder folder;
  Documents documents(with_simulator_package({}));
  const std::string desk = documents.open("package://srf_simulator/objects/desk.yaml"), before = read(desk);
  CHECK(documents.built_in(desk));
  documents.set(desk, {"mass"}, Json(40.0));
  CHECK_THROWS_AS(documents.save(desk), std::exception);

  const std::string world = documents.create((folder.path / "world.yaml").string(), "objects:\n  d: {extends: package://srf_simulator/objects/desk.yaml}\n");
  const std::string mine = documents.save_as(desk, (folder.path / "deeper" / "my_desk.yaml").string());
  CHECK(read(desk) == before && !documents.modified(desk));
  CHECK(!documents.built_in(mine) && !documents.modified(mine));
  const auto object = ObjectConfig::load(mine, documents.paths());  // 다른 폴더에서도 메시와 그림을 찾는다
  CHECK(object.physics.mass == 40.0 && object.parts.size() == ObjectConfig::load(desk, documents.paths()).parts.size());

  CHECK(documents.uses(world, desk) == 1);
  CHECK(documents.retarget(world, desk, mine) == 1 && documents.uses(world, desk) == 0 && documents.uses(world, mine) == 1);
  CHECK(WorldConfig::load(world, documents.paths(), documents.texts()).objects[0].physics.mass == 40.0);
}

// 저장한 폴더만 다른 데로 옮겨도 열린다: 월드에 놓인 것이 모두 그 안에 있다
SRF_TEST(saved_under_another_name_takes_everything_along) {
  Folder folder;
  const Paths own = with_simulator_package({});
  const fs::path data = own.packages.at("srf_simulator");
  fs::create_directories(folder.path / "from");
  for (const char* map : {"", "_normal", "_rough"}) fs::copy_file(data / "textures" / ("wood" + std::string(map) + ".jpg"), folder.path / "from" / ("skin" + std::string(map) + ".jpg"));
  fs::copy_file(data / "textures" / "wood_rough.jpg", folder.path / "from" / "skin_metallic.jpg");
  CHECK(editor::is_picture("a/Skin.JPG") && !editor::is_picture("a/skin.yaml"));
  CHECK(!editor::is_companion((folder.path / "from" / "skin.jpg").string()) && editor::is_companion((folder.path / "from" / "skin_metallic.jpg").string()));
  CHECK(!editor::is_companion((data / "textures" / "brushed_metal.jpg").string()));
  folder.write("from/lid.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
  folder.write("from/LICENSE.txt", "CC BY 4.0");
  folder.write("from/mine.yaml", "# 뚜껑\nbody_type: static\nparts:\n  lid: {shape: mesh, mesh: ./lid.obj, texture: ./skin.jpg}\n");
  Documents documents(with_simulator_package({{{"mine", (folder.path / "from").string()}}}));
  const std::string world = documents.create((folder.path / "new.yaml").string(),
      "extends: package://srf_simulator/worlds/office.yaml\nobjects:\n  a: {extends: ./from/mine.yaml}\n  b: {extends: package://mine/mine.yaml}\n"
      "  c: {extends: package://srf_simulator/objects/desk.yaml}\nrobots:\n  r: {extends: package://srf_simulator/robots/turtlebot3_manipulation.yaml}\n");
  const auto before = WorldConfig::load(world, documents.paths(), documents.texts());
  fs::create_directories(folder.path / "to" / "room");  // 같은 이름의 폴더가 있으면 그 옆에
  const std::string saved = documents.save_as(world, (folder.path / "to" / "room.yaml").string());
  CHECK(fs::path(saved) == fs::weakly_canonical(folder.path / "to" / "room_2" / "room.yaml"));
  fs::remove_all(folder.path / "from");
  fs::rename(folder.path / "to" / "room_2", folder.path / "given");
  const fs::path given = folder.path / "given";
  // 밖을 가리키는 줄이 하나도 없다
  for (const auto& entry : fs::recursive_directory_iterator(given))
    if (entry.path().extension() == ".yaml") CHECK(read(entry.path().string()).find("package://") == std::string::npos);
  const auto after = WorldConfig::load((given / "room.yaml").string(), own);
  CHECK(after.objects.size() == before.objects.size());
  const std::string root = fs::weakly_canonical(given).string() + "/";
  const std::function<void(const ObjectConfig&, const ObjectConfig&)> inside = [&](const ObjectConfig& was, const ObjectConfig& is) {
    CHECK(was.parts.size() == is.parts.size() && was.objects.size() == is.objects.size());
    for (std::size_t i = 0; i < is.parts.size(); ++i) {
      const SolidPart &a = was.parts[i].second, &b = is.parts[i].second;
      CHECK((a.mesh == nullptr) == (b.mesh == nullptr) && (a.mesh == nullptr || a.mesh->positions == b.mesh->positions));
      CHECK(a.surface.texture.empty() == b.surface.texture.empty());
      for (const std::string& file : {b.mesh_file, b.surface.texture}) CHECK(file.empty() || fs::weakly_canonical(file).string().rfind(root, 0) == 0);
    }
    for (std::size_t i = 0; i < is.objects.size(); ++i) inside(was.objects[i], is.objects[i]);
  };
  for (std::size_t i = 0; i < after.objects.size(); ++i) inside(before.objects[i], after.objects[i]);
  const auto& urdf = after.robots.at(0).object.urdf;
  CHECK(fs::weakly_canonical(urdf).string().rfind(root, 0) == 0 && read(urdf).find("package://turtlebot3_description") == std::string::npos);
  World made(after, robots::make_robot);  // 로봇의 메시까지 읽힌다
  CHECK(read((given / "objects" / "mine.yaml").string()).find("# 뚜껑") != std::string::npos && fs::exists(given / "objects" / "desk_2.yaml") && !fs::exists(given / "objects" / "mine_2.yaml"));
  for (const char* file : {"textures/skin.jpg", "textures/skin_normal.jpg", "textures/skin_rough.jpg", "textures/skin_metallic.jpg", "textures/LICENSE.txt", "meshes/mine/lid.obj", "objects/LICENSE.txt"}) CHECK(fs::exists(given / file));
}
