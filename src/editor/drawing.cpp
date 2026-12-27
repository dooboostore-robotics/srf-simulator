#include "drawing.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/arm_robot.hpp"

namespace srf_simulator::editor {

using srf_engine::Json;
namespace yaml = srf_engine::yaml;

WorldConfig alone(const std::string& path, const Paths& paths, const Texts& texts) {
  Texts read = texts;
  if (yaml::load(path, paths, {}, texts).contains("joint")) {  // 다른 물건 안에 들어가는 것 (서랍): 여기서는 관절 없이 혼자 보인다
    std::string text;
    if (const auto found = texts.find(path); found != texts.end()) {
      text = found->second;
    } else {
      std::stringstream stream;
      stream << std::ifstream(path).rdbuf();
      text = stream.str();
    }
    const Json written = yaml::parse(text);
    Json rest = Json::object();
    for (const auto& [key, value] : written.as_object()) if (key != "joint") rest[key] = value;
    if (written.contains("extends")) rest["joint"] = Json();
    read[path] = yaml::update(text, rest);
  }
  WorldConfig out;
  out.objects.push_back(ObjectConfig::load(path, paths, read));
  out.objects[0].name = "object";
  out.objects[0].pose = {};
  return out;
}

render::Lighting lighting_of(const LightingConfig& light) {
  render::Lighting out;
  // 보통 빛은 어두운 제품 사진에 맞춘 것이라 칠한 면이 하얗게 난다 (data/worlds/room.yaml)
  out.key *= 0.6F, out.fill *= 0.6F;
  for (auto* color : {&out.sky, &out.ground}) for (auto& value : *color) value *= 0.6F;
  if (light.key) out.key = static_cast<float>(*light.key);
  if (light.fill) out.fill = static_cast<float>(*light.fill);
  const auto direction = [](const auto& from, render::Vec3& to) { if (from) to = {(*from)[0], (*from)[1], (*from)[2]}; };
  const auto color = [](const auto& from, render::Color& to) { if (from) to = {static_cast<float>((*from)[0]), static_cast<float>((*from)[1]), static_cast<float>((*from)[2])}; };
  direction(light.key_direction, out.key_direction), direction(light.fill_direction, out.fill_direction);
  color(light.sky, out.sky), color(light.ground, out.ground), color(light.background, out.background);
  return out;
}

const ObjectConfig* config_of(const WorldConfig& world, const WorldObject& object) {
  const std::string top = object.name.substr(0, object.name.find('/'));
  const auto found = std::find_if(world.objects.begin(), world.objects.end(), [&](const auto& one) { return one.name == top; });
  if (found != world.objects.end()) return &*found;
  const auto robot = std::find_if(world.robots.begin(), world.robots.end(), [&](const auto& one) { return one.name == top; });
  return robot == world.robots.end() ? nullptr : &robot->object;
}

void draw_object(const WorldObject& object, const ObjectConfig& config, int id, RobotMeshes& meshes, std::vector<render::Instance>& out, std::vector<render::Instance>& overhead) {
  if (config.urdf.empty()) {
    std::vector<RobotVisual> visuals;
    object.visuals(visuals);
    return render::add_visual_instances(visuals, id, out, &overhead);
  }
  auto& mesh = meshes[config.urdf];
  if (!mesh) mesh = std::make_shared<render::RobotMesh>(config.urdf, config.packages), mesh->hide_link("end_effector_link");
  const std::size_t first = out.size();
  const auto* robot = dynamic_cast<const SimulatorRobot*>(&object);
  robot != nullptr ? mesh->add_instances(*robot, robot->state().joints, out) : mesh->add_instances(object.pose, {}, out);
  for (std::size_t i = first; i < out.size(); ++i) {
    out[i].id = id;
    if (robot == nullptr) out[i].pose.t.z += config.pose.z;
  }
}

void Box::add(const render::Instance& instance) {
  if (!instance.mesh) return;
  for (const auto& triangle : instance.mesh->positions) {
    for (const auto& corner : triangle) {
      const render::Vec3 p = instance.pose.apply({corner.x, corner.y, corner.z});
      low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
      high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
    }
  }
}
double Box::span() const { return empty() ? 0.0 : std::hypot(high.x - low.x, high.y - low.y, high.z - low.z); }

QImage picture_of(const std::string& path, bool world, const Paths& paths, int width, int height) {
  const WorldConfig config = world ? WorldConfig::load(path, paths) : alone(path, paths, {});
  const World made(config, robots::make_robot);
  RobotMeshes meshes;
  std::vector<render::Instance> instances, overhead;
  for (const auto& object : made.objects()) if (const auto* own = config_of(config, *object)) draw_object(*object, *own, 1, meshes, instances, overhead);
  Box box;
  for (const auto& instance : instances) box.add(instance);
  if (box.empty()) {  // 천장 · 조명처럼 머리 위에 있는 것뿐이다
    instances = overhead;
    for (const auto& instance : instances) box.add(instance);
  }
  render::Camera camera;
  camera.width = width, camera.height = height;
  camera.set_fov(0.7);
  const render::Vec3 at = box.empty() ? render::Vec3{} : box.middle();
  const double distance = std::max(0.05, box.span()) * (world ? 1.25 : 1.45), side = 0.6, up = world ? 0.95 : 0.45;
  camera.near = distance * 0.01, camera.far = distance * 4.0;
  camera.world_from_optical = render::Pose::scale_free_look({at.x + distance * std::cos(up) * std::cos(side), at.y - distance * std::cos(up) * std::sin(side), at.z + distance * std::sin(up)}, at);
  render::Lighting light = lighting_of(config.lighting);
  light.background = {0.2F, 0.21F, 0.23F};
  render::Frame frame;
  render::RenderOptions options;
  options.threads = 1;
  options.vignette = 0.0F;
  render::render(camera, instances, light, frame, options);
  return QImage(frame.rgb.data(), frame.width, frame.height, frame.width * 3, QImage::Format_RGB888).copy();
}

}  // namespace srf_simulator::editor
