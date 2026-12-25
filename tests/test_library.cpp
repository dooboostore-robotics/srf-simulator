// data/objects 의 물건 파일 전부 × 모양 전부 (제 모양 + one_of): 읽히나, 모양이 다 다른가, 그림 · 거칠기가 있나, 녹슨 그림이 금속은 아닌가, 놓으면 서 있나
#include <algorithm>
#include <filesystem>
#include <set>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"

using namespace srf_simulator;

namespace {

const Packages kPackages = with_simulator_package({});

std::vector<std::string> names() {
  std::vector<std::string> out;
  for (const auto& file : std::filesystem::directory_iterator(kPackages.at("srf_simulator") + "/objects")) if (file.path().extension() == ".yaml") out.push_back(file.path().stem().string());
  std::sort(out.begin(), out.end());
  return out;
}

World place(const std::string& name, bool seeded, std::size_t seed) {
  const std::string path = "/tmp/srf_test_library.yaml";  // 글만 넘긴다
  return World(WorldConfig::load(path, kPackages, {{path, "objects: {it: {extends: package://srf_simulator/objects/" + name + ".yaml" + (seeded ? ", seed: " + std::to_string(seed) : "") + "}}\n"}}));
}

}  // namespace

SRF_TEST(library_every_shape_of_every_object) {
  const auto files = names();
  CHECK(files.size() > 140);
  std::size_t all = 0;
  for (const auto& name : files) {
    if (name == "drawer") continue;  // 부모가 있어야 놓인다
    const auto config = ObjectConfig::load(kPackages.at("srf_simulator") + "/objects/" + name + ".yaml", kPackages);
    std::set<double> looks;
    const std::size_t count = 1 + config.one_of.size();
    for (std::size_t seed = 0; seed < count; ++seed, ++all) {
      World world = place(name, !config.one_of.empty(), seed);
      double look = 0.0, weight = 1.0;
      std::size_t triangles = 0;
      const auto say = [&](const std::string& what) { std::printf("  %s seed %zu: %s\n", name.c_str(), seed, what.c_str()); };
      for (const auto& object : world.objects()) {
        std::vector<RobotVisual> visuals;
        object->visuals(visuals);
        for (const auto& v : visuals) {
          look += weight * (v.color[0] + 2.0 * v.color[1] + 3.0 * v.color[2] + v.size[0] + v.size[1] + 5.0 * v.transform.rotation.z + v.transform.translation.x + 2.0 * v.transform.translation.y + static_cast<double>(std::hash<std::string>{}(v.texture) % 997));
          if (v.mesh) for (const auto& p : v.mesh->positions) look += weight * (p[0] + 2.0 * p[1] + 3.0 * p[2]);
          if (v.mesh) triangles += v.mesh->indices.size() / 3;
          weight += 0.37;
          const bool image = v.texture.empty() || std::filesystem::exists(v.texture), rusty = v.metallic > 0.0 && v.texture.find("metal_1") != std::string::npos;
          if (!image) say("그림이 없다 " + v.texture);
          if (rusty) say("녹슨 그림이 금속이다");
          CHECK(image && !rusty);
        }
        std::vector<render::Instance> instances;
        render::add_visual_instances(visuals, -1, instances);
        for (const auto& i : instances) CHECK(i.material.blend == render::Blend::Multiply || i.material.rough_map || i.material.roughness);
      }
      looks.insert(look);
      if (triangles > 60000) say("삼각형 " + std::to_string(triangles));
      const auto* it = dynamic_cast<const Solid*>(world.find("it"));
      if (it == nullptr || it->is_static || it->body.empty()) continue;
      for (int i = 0; i < 150; ++i) world.step(0.01);
      const double moved = std::hypot(it->pose.x, it->pose.y), tilt = std::hypot(it->orientation[1], it->orientation[2]);
      const bool stands = moved < 0.01 && std::abs(it->z) < 0.03 && tilt < 0.02;
      if (!stands) say("안 서 있다: " + std::to_string(moved) + " m, 높이 " + std::to_string(it->z) + ", 기울기 " + std::to_string(tilt));
      CHECK(stands);
    }
    if (looks.size() != count) std::printf("  %s: 모양 %zu 가운데 %zu 만 다르다\n", name.c_str(), count, looks.size());
    CHECK_EQ(count, looks.size());
  }
  std::printf("  파일 %zu, 모양 %zu\n", files.size(), all);
}
