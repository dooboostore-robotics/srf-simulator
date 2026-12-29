// .dae: 장면의 자리 · 단위 · 배율 · 다각형 · 재질의 색, 그리고 거울로 뒤집힌 도형의 앞뒤
#include <filesystem>
#include <fstream>
#include <string>

#include <unistd.h>

#include "srf_simulator/render/collada_file.hpp"
#include "test_framework.hpp"

using srf_simulator::render::ColladaFile;

namespace {
struct File {
  std::filesystem::path path = std::filesystem::temp_directory_path() / ("srf_collada_" + std::to_string(::getpid()) + ".dae");
  explicit File(const std::string& matrix, const std::string& indices = "0 0 1 0 2 0 3 0") {
    std::ofstream(path) << R"(<?xml version="1.0"?><COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1"><asset><unit name="centimeter" meter="0.01"/></asset>
<library_effects><effect id="red-effect"><profile_COMMON><technique><lambert><emission><color>0 0 0 1</color></emission><diffuse><color>0.8 0.1 0.2 1</color></diffuse></lambert></technique></profile_COMMON></effect></library_effects>
<library_materials><material id="red"><instance_effect url="#red-effect"/></material></library_materials>
<library_geometries><geometry id="square"><mesh>
<source id="at"><float_array id="at-array" count="12">0 0 0  100 0 0  100 1e2 0  0 100 0</float_array><technique_common><accessor source="#at-array" count="4" stride="3"/></technique_common></source>
<source id="up"><float_array id="up-array" count="3">0 0 1</float_array><technique_common><accessor source="#up-array" count="1" stride="3"/></technique_common></source>
<vertices id="points"><input semantic="POSITION" source="#at"/></vertices>
<polylist material="paint" count="1"><input semantic="VERTEX" source="#points" offset="0"/><input semantic="NORMAL" source="#up" offset="1"/><vcount>4</vcount><p>)" << indices << R"(</p></polylist>
</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="s"><node><matrix>)" << matrix << R"(</matrix><instance_geometry url="#square"><bind_material><technique_common><instance_material symbol="paint" target="#red"/></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes></COLLADA>)";
  }
  ~File() { std::filesystem::remove(path); }
};
}  // namespace

SRF_TEST(collada_shapes_stand_where_the_scene_puts_them_in_metres_with_their_colour) {
  const File file("1 0 0 0  0 1 0 0  0 0 1 50  0 0 0 1");
  const ColladaFile dae(file.path.string(), {2.0, 1.0, 1.0});
  CHECK_EQ(std::size_t{1}, dae.parts().size());
  const auto& part = dae.parts().front();
  CHECK(part.color.has_value());
  CHECK_NEAR(0.8, (*part.color)[0], 1e-6);
  CHECK_EQ(std::size_t{2}, part.mesh->triangle_count());  // 사각형 하나
  const auto& far = part.mesh->positions[0][2];
  CHECK_NEAR(2.0, far.x, 1e-6), CHECK_NEAR(1.0, far.y, 1e-6), CHECK_NEAR(0.5, far.z, 1e-6);
  CHECK_NEAR(1.0, part.mesh->normals[0][0].z, 1e-6);
}

SRF_TEST(collada_a_mirrored_shape_keeps_its_front) {
  const File file("-1 0 0 0  0 1 0 0  0 0 1 0  0 0 0 1");
  const auto mesh = ColladaFile(file.path.string(), {1.0, 1.0, 1.0}).parts().front().mesh;
  const auto& [a, b, c] = mesh->positions[0];
  CHECK((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > 0.0F);  // 위에서 보아 여전히 반시계
  CHECK_NEAR(1.0, mesh->normals[0][0].z, 1e-6);
}

SRF_TEST(collada_says_what_is_wrong) {
  const File file("1 0 0 0  0 1 0 0  0 0 1 0  0 0 0 1", "0 0 1 0 9 0 3 0");
  std::string why;
  try {
    const ColladaFile dae(file.path.string(), {1.0, 1.0, 1.0});
  } catch (const std::exception& error) {
    why = error.what();
  }
  CHECK(why.find("no such vertex: 9") != std::string::npos);
}
