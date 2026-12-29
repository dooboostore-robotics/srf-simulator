// 월드 파일 (docs/config.md) 을 읽어 돌려 보는 도구. 창 없이.
//   srf_simulator_world <월드.yaml> [--physics <물성.yaml>] [--package 이름=폴더]... [--seconds 1]
//                       [--seed 숫자|random] [--picture out.png] [--save out.yaml] [--save-changes out.yaml]
//                       [--view x,y,z,x,y,z] 그림을 볼 자리와 바라볼 점 [--fov 도]
//   srf_simulator_world --objects [--package 이름=폴더]...     물려받을 수 있는 물건 파일의 목록
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <set>
#include <sstream>
#include <string>

#include <QImage>

#include "srf_engine/util/i18n/error.hpp"
#include "srf_engine/util/i18n/language.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"

namespace i18n = srf_engine::i18n;

namespace {

using namespace srf_simulator;

// 위에서 비스듬히: 물건이 모두 들어오게
void picture(const World& world, const LightingConfig& light, const std::string& path, const std::vector<double>& view, double fov) {
  double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9, top = 0.0;
  std::vector<render::Instance> instances;
  render::add_basic_world_instances(world, instances);
  for (const auto& object : world.objects()) {
    x0 = std::min(x0, object->pose.x), x1 = std::max(x1, object->pose.x), y0 = std::min(y0, object->pose.y), y1 = std::max(y1, object->pose.y);
    top = std::max(top, object->z + object->height);
    if (const auto* robot = dynamic_cast<const SimulatorRobot*>(object.get())) {
      const ObjectConfig body = robot->config().object;
      render::RobotMesh mesh(body.urdf, body.packages);
      mesh.hide_link("end_effector_link");  // 표시용 빨간 상자
      mesh.add_instances(*robot, robot->state().joints, instances);
    }
  }
  if (x1 < x0) x0 = y0 = -1.0, x1 = y1 = 1.0;
  const double cx = (x0 + x1) / 2.0, cy = (y0 + y1) / 2.0, span = std::max({x1 - x0, y1 - y0, 0.5}) + 1.2 * top;
  render::Camera camera;
  camera.width = 1200, camera.height = 900;
  camera.set_fov(0.9);
  camera.world_from_optical = render::Pose::scale_free_look({cx - 0.25 * span, cy - 1.05 * span, 0.95 * span}, {cx, cy - 0.06 * span, 0.3 * top});
  if (!view.empty()) camera.width = 1280, camera.height = 720, camera.set_fov(fov), camera.world_from_optical = render::Pose::scale_free_look({view[0], view[1], view[2]}, {view[3], view[4], view[5]});
  render::Lighting lighting;
  if (light.key) lighting.key = static_cast<float>(*light.key);
  if (light.fill) lighting.fill = static_cast<float>(*light.fill);
  const auto direction = [](const auto& from, render::Vec3& to) { if (from) to = {(*from)[0], (*from)[1], (*from)[2]}; };
  const auto color = [](const auto& from, render::Color& to) { if (from) to = {static_cast<float>((*from)[0]), static_cast<float>((*from)[1]), static_cast<float>((*from)[2])}; };
  direction(light.key_direction, lighting.key_direction), direction(light.fill_direction, lighting.fill_direction);
  color(light.sky, lighting.sky), color(light.ground, lighting.ground), color(light.background, lighting.background);
  render::Frame frame;
  render::RenderOptions options;
  render::render(camera, instances, lighting, frame, options);
  QImage image(frame.width, frame.height, QImage::Format_RGB888);
  for (int y = 0; y < frame.height; ++y) std::copy_n(frame.rgb.data() + static_cast<std::size_t>(y) * frame.width * 3, static_cast<std::size_t>(frame.width) * 3, image.scanLine(y));
  if (!image.save(QString::fromStdString(path))) throw i18n::Error("srf-simulator.world.cannot_write_the_image", path.c_str());
}

int run(int argc, char** argv) {
  std::string seed;
  std::string world_file, physics_file, picture_file, save_file, changes_file;
  double seconds = 1.0, fov = 0.9;
  std::vector<double> view;
  bool list = false;
  Packages packages;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw i18n::Error("srf-simulator.world.needs_a_value", a.c_str());
      return argv[++i];
    };
    if (a == "--physics") physics_file = next();
    else if (a == "--picture") picture_file = next();
    else if (a == "--save") save_file = next();
    else if (a == "--save-changes") changes_file = next();
    else if (a == "--seconds") seconds = std::stod(next());
    else if (a == "--seed") seed = next();
    else if (a == "--fov") fov = std::stod(next()) * 3.14159265358979323846 / 180.0;
    else if (a == "--view") {
      std::stringstream numbers(next());
      for (std::string one; std::getline(numbers, one, ',');) view.push_back(std::stod(one));
      if (view.size() != 6) throw i18n::Error("srf-simulator.world.view_takes_six_numbers_the");
    }
    else if (a == "--objects") list = true;
    else if (a == "--lang") (void)next();  // main 이 읽었다
    else if (a == "--package") {
      const std::string value = next();
      const auto at = value.find('=');
      if (at == std::string::npos || at == 0 || at + 1 == value.size()) throw i18n::Error("srf-simulator.world.package_takes_name_folder", value.c_str());
      if (!packages.emplace(value.substr(0, at), value.substr(at + 1)).second) throw i18n::Error("srf-simulator.world.the_same_package_name_twice", value.substr(0, at).c_str());
    } else if (a.rfind("--", 0) == 0 || !world_file.empty()) throw i18n::Error("srf-simulator.world.unknown_argument", a.c_str());
    else world_file = a;
  }
  const Paths paths = with_simulator_package(packages);
  if (list) {
    for (const auto& [name, folder] : paths.packages) {
      std::set<std::string> files;
      const auto objects = std::filesystem::path(folder) / "objects";
      if (std::filesystem::is_directory(objects))
        for (const auto& entry : std::filesystem::directory_iterator(objects)) if (entry.path().extension() == ".yaml") files.insert(entry.path().filename().string());
      for (const auto& file : files) std::printf("package://%s/objects/%s\n", name.c_str(), file.c_str());
    }
    return 0;
  }
  if (world_file.empty()) throw i18n::Error("srf-simulator.world.give_a_world_file_srf");
  for (const auto& [name, folder] : paths.packages) std::printf("package %s = %s\n", name.c_str(), folder.c_str());
  WorldConfig config = WorldConfig::load(world_file, paths);
  if (!seed.empty()) config.seed = Seed::parse(seed);
  if (!physics_file.empty()) for (const auto& note : config.apply(PhysicsConfig::load(physics_file, paths))) std::printf("%s\n", note.c_str());
  World world(config, robots::make_robot);
  world.step(0.002);  // 첫 걸음에 물리 모델을 만든다: 재는 시간에서 뺀다
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < static_cast<int>(std::lround(seconds / 0.01)); ++i) world.step(0.01);
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  std::fputs(i18n::text("srf-simulator.world.objects_bodies_shapes_contacts_s", world_file.c_str(), config.objects.size(), static_cast<int>(world.physics()->model()->nbody), static_cast<int>(world.physics()->model()->ngeom), static_cast<int>(world.physics()->data()->ncon), seconds, took, seconds / std::max(took, 1e-9)).c_str(), stdout);
  if (!picture_file.empty()) picture(world, config.lighting, picture_file, view, fov);
  if (!save_file.empty()) world.config().save(save_file, paths);
  if (!changes_file.empty()) world.config().save_changes(changes_file, paths);
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto flag = std::find(argv, argv + argc, std::string("--lang"));
    srf_engine::i18n::set_language(srf_engine::i18n::choose_language(flag + 1 < argv + argc ? *(flag + 1) : ""));
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", srf_engine::i18n::local_message(error).c_str());
    return 1;
  }
}
