// 오브젝트 갤러리: 물건 파일 하나를 seed 0 ~ N-1 로 놓아 나란히 그린 사진 한 장 (CPU 렌더러, 창 없음). 카메라는 물건 크기에 맞춘다
//   seed 마다 모양이 달라지는지 눈으로 확인하는 도구 — 물건 파일을 만들거나 고칠 때마다 돌려 본다.
//   사용: srf_simulator_object_gallery <이름 또는 파일.yaml> [--seeds 4] [--out gallery.png] [--size 480]     (이 라이브러리의 이름: --list)
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <set>
#include <string>
#include <vector>

#include <QImage>

#include "srf_engine/math.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_engine/util/i18n/error.hpp"
#include "srf_engine/util/i18n/language.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/world.hpp"

namespace i18n = srf_engine::i18n;

namespace {
namespace render = srf_simulator::render;

// 그리는 것을 다 담는 상자의 가운데와 반지름
std::pair<std::array<double, 3>, double> bounds(const srf_simulator::World& world) {
  std::array<double, 3> low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
  std::vector<srf_simulator::RobotVisual> visuals;
  for (const auto& object : world.objects()) object->visuals(visuals);
  for (const auto& v : visuals) {
    if (v.decal) continue;
    std::vector<srf_engine::msgs::Point> points;
    if (v.mesh) for (const auto& p : v.mesh->positions) points.push_back({p[0], p[1], p[2]});
    const bool box = v.type == srf_simulator::RobotVisualType::Box;
    const double x = box ? v.size[0] / 2 : v.radius, y = box ? v.size[1] / 2 : v.radius, z = box ? v.size[2] / 2 : std::max(v.radius, v.length / 2);
    if (!v.mesh) for (int k = 0; k < 8; ++k) points.push_back({(k & 1) != 0 ? x : -x, (k & 2) != 0 ? y : -y, (k & 4) != 0 ? z : -z});
    for (const auto& p : points) {
      const auto at = srf_engine::math::apply(v.transform, p);
      const std::array<double, 3> q{at.x, at.y, at.z};
      for (std::size_t i = 0; i < 3; ++i) low[i] = std::min(low[i], q[i]), high[i] = std::max(high[i], q[i]);
    }
  }
  return {{(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, (low[2] + high[2]) / 2}, std::hypot(high[0] - low[0], high[1] - low[1], high[2] - low[2]) / 2};
}

}  // namespace

int main(int argc, char** argv) {
  using namespace srf_simulator;
  i18n::set_language(i18n::choose_language());
  std::string name, out = "gallery.png";
  int seeds = 4, size = 480;
  const Paths paths = with_simulator_package({});
  const std::string folder = paths.packages.at("srf_simulator") + "/objects/";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--list") {
      std::set<std::string> names;
      for (const auto& file : std::filesystem::directory_iterator(folder)) if (file.path().extension() == ".yaml") names.insert(file.path().stem().string());
      for (const auto& one : names) std::printf("%s\n", one.c_str());
      return 0;
    }
    if (a == "--seeds" && i + 1 < argc) seeds = std::max(1, std::atoi(argv[++i]));
    else if (a == "--out" && i + 1 < argc) out = argv[++i];
    else if (a == "--size" && i + 1 < argc) size = std::max(96, std::atoi(argv[++i]));
    else name = a;
  }
  if (name.empty()) {
    std::fputs(i18n::text("srf-simulator.object_gallery.usage_srf_simulator_object_gallery").c_str(), stderr);
    return 1;
  }
  const std::string file = name.ends_with(".yaml") ? std::filesystem::absolute(name).string() : folder + name + ".yaml";
  QImage sheet(size * seeds, size * 3 / 4, QImage::Format_RGB888);
  for (int s = 0; s < seeds; ++s) try {
    WorldConfig config;
    config.objects = {ObjectConfig::load(file, paths)};
    config.seed = Seed{static_cast<std::uint32_t>(s)};
    if (!config.objects[0].one_of.empty()) config.objects[0].seed = config.seed;
    World world(config);
    world.step(0.01);  // URDF 물건의 자리는 물리가 한 번 돈 뒤에 있다
    std::vector<render::Instance> instances;
    render::add_basic_world_instances(world, instances);
    render::Camera camera;
    camera.width = size, camera.height = size * 3 / 4;
    camera.set_fov(0.9);
    const auto [at, radius] = bounds(world);
    const double az = 0.6, d = 2.4 * radius;  // 앞 오른쪽 위에서 비스듬히
    camera.world_from_optical = render::Pose::scale_free_look({at[0] + d * std::cos(az), at[1] - d * std::sin(az), at[2] + 0.35 * d}, {at[0], at[1], at[2]});
    render::Frame frame;
    render::RenderOptions options;
    options.threads = 4;
    render::Lighting light;  // 카메라 시뮬의 밝기는 어두운 제품 사진에 맞춘 것이라 칠한 면이 하얗게 난다: 갤러리는 그 0.6 배
    light.key *= 0.6F, light.fill *= 0.6F;
    for (auto* c : {&light.sky, &light.ground}) for (auto& value : *c) value *= 0.6F;
    render::render(camera, instances, light, frame, options);  // CPU 렌더러 (창 · GPU 없이)
    for (int y = 0; y < frame.height; ++y) {
      std::copy_n(frame.rgb.data() + static_cast<std::size_t>(y) * frame.width * 3, static_cast<std::size_t>(frame.width) * 3, sheet.scanLine(y) + static_cast<std::size_t>(s) * size * 3);
    }
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", i18n::local_message(error).c_str());
    return 1;
  }
  if (!sheet.save(QString::fromStdString(out))) {
    std::fputs(i18n::text("srf-simulator.object_gallery.cannot_save", out.c_str()).c_str(), stderr);
    return 1;
  }
  std::printf("%s (%s × %d seeds)\n", out.c_str(), name.c_str(), seeds);
  return 0;
}
