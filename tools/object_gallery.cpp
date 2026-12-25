// 오브젝트 갤러리: 같은 오브젝트를 seed 0 ~ N-1 로 만들어 나란히 그린 사진 한 장 (CPU 렌더러, 창 없음).
//   seed 마다 형태 · 구조가 달라지는지 눈으로 확인하는 도구 — 오브젝트를 만들거나 고칠 때마다 돌려 본다.
//   사용: srf_simulator_object_gallery <이름> [--seeds 4] [--out gallery.png] [--size 480]     (이름 목록: --list)
//   srf_simulator_object_gallery --export <폴더>  이름마다 물건 파일 (<이름>.yaml + meshes/) 로 쓴다. 파일로 못 적는 것은 이름과 까닭을 말한다
//   새 오브젝트는 tools/gallery/<그룹>.cpp 의 표에 한 줄 더한다 (이름, 만드는 식, 카메라 거리 · 높이 · 바라보는 높이).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <QImage>

#include "gallery/entry.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/world.hpp"

namespace {

namespace render = srf_simulator::render;
using gallery::Entry;

const std::vector<Entry>& entries() {
  static const std::vector<Entry> table = [] {
    std::vector<Entry> all;
    gallery::add_furniture(all);
    gallery::add_devices(all);
    gallery::add_building(all);
    gallery::add_town(all);
    gallery::add_items(all);
    return all;
  }();
  return table;
}

}  // namespace

int main(int argc, char** argv) {
  std::string name, out = "gallery.png";
  int seeds = 4, size = 480;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--list") {
      for (const auto& e : entries()) std::printf("%s\n", e.name);
      return 0;
    }
    if (a == "--export" && i + 1 < argc) {
      const std::string folder = argv[++i];
      const auto packages = srf_simulator::with_simulator_package({});
      int refused = 0;
      for (const auto& e : entries()) {
        if (!name.empty() && name != e.name) continue;
        try {
          const auto object = e.make(0);
          const auto* solid = dynamic_cast<const srf_simulator::Solid*>(object.get());
          if (solid == nullptr) throw std::runtime_error("부품으로 된 물건이 아니다");
          auto config = solid->config();
          config.name = e.name;
          config.save(folder + "/" + e.name + ".yaml", packages);
        } catch (const std::exception& error) {
          std::printf("못 씀 %s: %s\n", e.name, error.what());
          ++refused;
        }
      }
      return refused == 0 ? 0 : 2;
    }
    if (a == "--seeds" && i + 1 < argc) seeds = std::max(1, std::atoi(argv[++i]));
    else if (a == "--out" && i + 1 < argc) out = argv[++i];
    else if (a == "--size" && i + 1 < argc) size = std::max(96, std::atoi(argv[++i]));
    else name = a;
  }
  const Entry* entry = nullptr;
  for (const auto& e : entries()) {
    if (name == e.name) entry = &e;
  }
  if (entry == nullptr) {
    std::fprintf(stderr, "사용: srf_simulator_object_gallery <이름> [--seeds 4] [--out gallery.png] [--size 480]   (이름: --list)\n");
    return 1;
  }
  QImage sheet(size * seeds, size * 3 / 4, QImage::Format_RGB888);
  for (int s = 0; s < seeds; ++s) {
    const auto world = entry->world(static_cast<unsigned>(s));
    std::vector<render::Instance> instances;
    render::add_basic_world_instances(*world, instances);
    render::Camera camera;
    camera.width = size, camera.height = size * 3 / 4;
    camera.set_fov(0.9);
    const double az = 0.6, d = entry->distance;  // 앞 오른쪽 위에서 비스듬히
    camera.world_from_optical = render::Pose::scale_free_look({entry->look_x + d * std::cos(az), entry->look_y + d * std::sin(az) * -1.0, entry->eye_z}, {entry->look_x, entry->look_y, entry->look_z});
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
  }
  if (!sheet.save(QString::fromStdString(out))) {
    std::fprintf(stderr, "저장하지 못했다: %s\n", out.c_str());
    return 1;
  }
  std::printf("%s (%s × %d seeds)\n", out.c_str(), entry->name, seeds);
  return 0;
}
