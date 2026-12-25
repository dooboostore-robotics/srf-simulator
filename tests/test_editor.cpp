// 편집기의 문서 (src/editor/documents): 고치기 · 되돌리기 · 저장 · 다른 이름으로 저장
#include <filesystem>
#include <fstream>
#include <sstream>

#include "../src/editor/documents.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;
using editor::Documents;
using srf_engine::Json;
namespace fs = std::filesystem;

namespace {
struct Folder {
  fs::path path = fs::weakly_canonical(fs::temp_directory_path()) / "srf_editor_test";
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
  const std::string world = documents.open(folder.write("world.yaml", "objects:\n  a: {extends: box.yaml, pose: {x: 1.0}}\n"));
  CHECK(WorldConfig::load(world, documents.packages(), documents.texts()).objects[0].physics.mass == 3.0);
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
  const std::string mine = documents.open(folder.write("mine.yaml", "extends: base.yaml\nbody_type: static\nmass: 1.0\n"));
  documents.remove(mine, {"parts", "knob"});
  documents.remove(mine, {"mass"});
  CHECK(!documents.written(mine).contains("mass"));
  CHECK(ObjectConfig::load(mine, documents.packages(), documents.texts()).parts.size() == 1);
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
  const auto object = ObjectConfig::load(mine, documents.packages());  // 다른 폴더에서도 메시와 그림을 찾는다
  CHECK(object.physics.mass == 40.0 && object.parts.size() == ObjectConfig::load(desk, documents.packages()).parts.size());

  CHECK(documents.uses(world, desk) == 1);
  CHECK(documents.retarget(world, desk, mine) == 1 && documents.uses(world, desk) == 0 && documents.uses(world, mine) == 1);
  CHECK(WorldConfig::load(world, documents.packages(), documents.texts()).objects[0].physics.mass == 40.0);
}
