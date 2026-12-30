// 설정 넷 (물건 · 물성 · 로봇 · 월드) 의 읽기 · 쓰기. 파일 합치기 · 경로 · 검사는 srf_engine::load_config_file 한 곳이 한다
#include <algorithm>
#include <cstdio>
#include <limits>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <set>
#include <sstream>
#include <stdexcept>

#include "srf_engine/app_config.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/mesh/mesh_io.hpp"
#include "srf_simulator/objects/solid/texture_path.hpp"

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

using srf_engine::ConfigNode;
using srf_engine::Json;

namespace {

namespace fs = std::filesystem;

ConfigNode read(const std::string& path, const Paths& paths, const Texts& texts) {
  srf_engine::ConfigFileOptions options;
  options.paths = paths;
  options.texts = texts;
  options.path_fields = {"mesh", "texture", "urdf", "srdf"};
  options.removable = {"objects", "robots", "one_of"}, options.variants = "one_of";
  return srf_engine::load_config_file(path, options);
}

// 읽을 파일: 경로 그대로, 또는 package://<이름>/…
std::string file_of(const std::string& path, const Paths& paths) { return srf_engine::resolve_package_uri(paths.packages, path).value_or(path); }

std::string stem(const std::string& path) { return fs::path(path).stem().string(); }
// 저장이 시작할 글: 연 파일. 맨 위에서 물려받는 파일은 save 가 다 풀어 쓰므로 주석이 안 맞는다: 새 글로
std::string opened(const std::string& path) {
  if (path.empty() || !fs::exists(path)) return {};
  std::stringstream text;
  text << std::ifstream(path).rdbuf();
  return srf_engine::yaml::parse(text.str()).contains("extends") ? std::string() : path;
}
std::string file_name(const std::string& path) { return fs::path(path).filename().string(); }
// save_changes 가 시작할 글: 이미 같은 파일을 물려받는 파일이면 그 글 (다이얼을 되풀이해 저장해도 주석이 남는다), 아니면 새 글
std::string opened_changes(const std::string& path, const std::string& base, const Paths& paths) {
  if (!fs::exists(path)) return {};
  std::stringstream text;
  text << std::ifstream(path).rdbuf();
  const Json document = srf_engine::yaml::parse(text.str());
  return document["extends"].as_string() == srf_engine::portable_path(base, path, paths) ? path : std::string();
}

template <class T>
void put(Json& out, const std::string& key, const std::optional<T>& value) {
  if (value) out[key] = Json(*value);
}
// 보통 값이면 적지 않는다 (안 적은 칸 = 보통 값)
template <class T>
void put(Json& out, const std::string& key, const T& value, const T& usual) {
  if (!(value == usual)) out[key] = Json(value);
}
Json list(const std::array<double, 3>& values) {
  Json out = Json::array();
  for (const double value : values) out.push(value);
  return out;
}
std::array<double, 3> three(const std::vector<double>& v) { return {v[0], v[1], v[2]}; }

// ---- 물성: 이름 ↔ 칸 ----
const std::vector<std::pair<std::string, std::optional<double> SurfacePhysics::*>> kSurface{{"friction", &SurfacePhysics::friction},
                                                                                            {"torsional_friction", &SurfacePhysics::torsional_friction},
                                                                                            {"rolling_friction", &SurfacePhysics::rolling_friction},
                                                                                            {"restitution", &SurfacePhysics::restitution},
                                                                                            {"contact_time", &SurfacePhysics::contact_time}};
const std::vector<std::pair<std::string, std::optional<double> ObjectPhysics::*>> kObject{{"mass", &ObjectPhysics::mass}, {"grip_friction", &ObjectPhysics::grip_friction}, {"grip_stiffness", &ObjectPhysics::grip_stiffness}};

std::vector<std::string> names(bool object) {
  std::vector<std::string> out;
  for (const auto& [name, field] : kSurface) out.push_back(name);
  if (object) for (const auto& [name, field] : kObject) out.push_back(name);
  return out;
}

template <class Physics>
void checked(const ConfigNode& node, const Physics& physics, const std::string& where) {
  try {
    check(physics, where);
  } catch (const std::invalid_argument& error) {
    throw i18n::Error(i18n::Both{node.file() + ": " + error.what(), node.file() + ": " + i18n::local_message(error)});
  }
}
SurfacePhysics read_surface(const ConfigNode& node, const std::string& where) {
  SurfacePhysics out;
  for (const auto& [name, field] : kSurface) out.*field = node.number(name);
  checked(node, out, where);
  return out;
}
ObjectPhysics read_physics(const ConfigNode& node, const std::string& where) {
  ObjectPhysics out;
  static_cast<SurfacePhysics&>(out) = read_surface(node, where);
  for (const auto& [name, field] : kObject) out.*field = node.number(name);
  checked(node, out, where);
  return out;
}
Json write_surface(const SurfacePhysics& surface) {
  Json out = Json::object();
  for (const auto& [name, field] : kSurface) put(out, name, surface.*field);
  return out;
}
void write_physics(Json& out, const ObjectPhysics& physics) {
  for (const auto& [name, field] : kObject) put(out, name, physics.*field);
  for (const auto& [name, field] : kSurface) put(out, name, static_cast<const SurfacePhysics&>(physics).*field);
}

// ---- 자리 ----
const std::vector<std::pair<std::string, double ObjectPose::*>> kPose{{"x", &ObjectPose::x},       {"y", &ObjectPose::y},         {"z", &ObjectPose::z},
                                                                      {"roll", &ObjectPose::roll}, {"pitch", &ObjectPose::pitch}, {"yaw", &ObjectPose::yaw}};
ObjectPose read_pose(const ConfigNode& node, const std::vector<std::string>& known = {"x", "y", "z", "roll", "pitch", "yaw"}) {
  node.only(known);
  ObjectPose out;
  for (const auto& [name, field] : kPose) out.*field = node.number(name).value_or(0.0);
  return out;
}
Json write_pose(const ObjectPose& pose) {
  Json out = Json::object();
  for (const auto& [name, field] : kPose)
    if (name == "x" || name == "y" || std::abs(pose.*field) > 1e-9) out[name] = pose.*field;
  return out;
}

// ---- URDF 의 link ----
using LinkField = std::optional<double> LinkConfig::*;
struct LinkEntry {
  std::vector<std::string> path;  // 파일에서의 자리: joint.motor.gain
  LinkField field;
  enum { Any, NotNegative, Positive } range;
};
const std::vector<LinkEntry> kLink{{{"mass"}, &LinkConfig::mass, LinkEntry::Positive},
                                   {{"friction"}, &LinkConfig::friction, LinkEntry::NotNegative},
                                   {{"radius"}, &LinkConfig::radius, LinkEntry::Positive},
                                   {{"pose", "x"}, &LinkConfig::x, LinkEntry::Any},
                                   {{"pose", "y"}, &LinkConfig::y, LinkEntry::Any},
                                   {{"pose", "z"}, &LinkConfig::z, LinkEntry::Any},
                                   {{"joint", "damping"}, &LinkConfig::joint_damping, LinkEntry::NotNegative},
                                   {{"joint", "friction"}, &LinkConfig::joint_friction, LinkEntry::NotNegative},
                                   {{"joint", "position"}, &LinkConfig::joint_position, LinkEntry::Any},
                                   {{"joint", "encoder", "offset"}, &LinkConfig::encoder_offset, LinkEntry::Any},
                                   {{"joint", "motor", "gain"}, &LinkConfig::motor_gain, LinkEntry::Positive},
                                   {{"joint", "motor", "max_force"}, &LinkConfig::motor_force, LinkEntry::Positive}};

// ---- 로봇의 물성 ----
struct RobotEntry {
  std::vector<std::string> path;
  std::optional<double> RobotPhysics::*field;
  bool positive;
};
const std::vector<RobotEntry> kRobot{{{"drive", "left", "speed_ratio"}, &RobotPhysics::left_speed_ratio, true},
                                     {{"drive", "right", "speed_ratio"}, &RobotPhysics::right_speed_ratio, true},
                                     {{"current_ratio"}, &RobotPhysics::current_ratio, true},
                                     {{"command_delay"}, &RobotPhysics::command_delay, false},
                                     {{"status_delay"}, &RobotPhysics::status_delay, false}};

// path 의 마지막 칸을 품은 맵
ConfigNode holder(ConfigNode node, const std::vector<std::string>& path) {
  for (std::size_t i = 0; i + 1 < path.size(); ++i) node = node.map(path[i]);
  return node;
}
void place(Json& out, const std::vector<std::string>& path, double value) {
  Json* at = &out;
  for (const auto& key : path) at = &(*at)[key];
  *at = Json(value);
}
std::string dotted(const std::vector<std::string>& path) {
  std::string out;
  for (const auto& key : path) out += "." + key;
  return out;
}

RobotPhysics read_robot_physics(const ConfigNode& node) {
  RobotPhysics out;
  for (const auto& entry : kRobot) {
    const ConfigNode at = holder(node, entry.path);
    const auto value = at.number(entry.path.back());
    if (value && (*value < 0.0 || (entry.positive && *value == 0.0))) at.fail(entry.path.back(), entry.positive ? "srf-simulator.config.takes_a_number_above_0_2" : "srf-simulator.config.takes_a_number_from_0_4");
    out.*entry.field = value;
  }
  return out;
}
void write_robot_physics(Json& out, const RobotPhysics& physics) {
  for (const auto& entry : kRobot) if (physics.*entry.field) place(out, entry.path, *(physics.*entry.field));
}

LinkConfigs read_links(const ConfigNode& node, const std::string& urdf) {
  LinkConfigs out;
  std::set<std::string> known, movable;
  if (!urdf.empty()) {
    std::ifstream stream(urdf);
    std::stringstream text;
    text << stream.rdbuf();
    const auto robot = srf_engine::parse_urdf(text.str());
    for (const auto& link : robot.links) known.insert(link.name);
    for (const auto& one : robot.joints) if (one.movable()) movable.insert(one.child);
  }
  for (const auto& [name, value] : node.value().as_object()) {
    if (!urdf.empty() && known.count(name) == 0) {
      std::string names;
      for (const auto& link : known) names += " " + link;
      node.fail(name, "srf-simulator.config.the_urdf_has_no_such", names.c_str());
    }
    if (value.is_null()) node.fail(name, "srf-simulator.config.removing_a_link_of_the");
    const ConfigNode link = node.map(name), joint = link.map("joint");
    if (!urdf.empty() && link.has("joint") && movable.count(name) == 0) link.fail("joint", "srf-simulator.config.the_link_has_no_moving");
    link.only({"mass", "friction", "radius", "shape", "pose", "joint"}), link.map("pose").only({"x", "y", "z"}), joint.only({"damping", "friction", "position", "encoder", "motor"});
    joint.map("encoder").only({"offset"}), joint.map("motor").only({"gain", "max_force"});
    LinkConfig one;
    for (const auto& entry : kLink) {
      const ConfigNode at = holder(link, entry.path);
      one.*entry.field = at.number(entry.path.back());
      const auto& read = one.*entry.field;
      if (read && entry.range != LinkEntry::Any && (*read < 0.0 || (entry.range == LinkEntry::Positive && *read == 0.0))) at.fail(entry.path.back(), entry.range == LinkEntry::Positive ? "srf-simulator.config.takes_a_number_above_0_2" : "srf-simulator.config.takes_a_number_from_0_4");
    }
    one.shape = link.text("shape");
    if (one.shape && *one.shape != "ellipsoid") link.fail("shape", "srf-simulator.config.only_ellipsoid_is_known_left");
    out[name] = one;
  }
  return out;
}

Json write_links(const LinkConfigs& links) {
  Json out = Json::object();
  for (const auto& [name, link] : links) {
    for (const auto& entry : kLink) if (link.*entry.field) place(out[name], entry.path, *(link.*entry.field));
    if (link.shape) out[name]["shape"] = Json(*link.shape);
  }
  return out;
}

// ---- 부품 ----
const std::vector<std::pair<std::string, SolidShape>> kShapes{{"box", SolidShape::Box}, {"cylinder", SolidShape::Cylinder}, {"sphere", SolidShape::Sphere}, {"capsule", SolidShape::Capsule}, {"mesh", SolidShape::Mesh}};
std::optional<Seed> read_seed(const ConfigNode& node) {
  if (!node.has("seed")) return {};
  const Json& value = node.value()["seed"];
  const bool whole = value.is_number() && value.as_double() >= 0.0 && value.as_double() == std::floor(value.as_double()) && value.as_double() <= 4294967295.0;
  try {
    return Seed::parse(value.is_string() ? value.as_string() : whole ? std::to_string(value.as_int()) : value.dump());
  } catch (const std::runtime_error& error) {
    node.fail("seed", error);
  }
}
const std::vector<std::pair<const char*, std::optional<double> SoftConfig::*>> kSoft{{"stiffness", &SoftConfig::stiffness}, {"core", &SoftConfig::core}, {"yield", &SoftConfig::yield}, {"residue", &SoftConfig::residue}};
SoftConfig read_soft(const ConfigNode& node) {
  node.only({"stiffness", "core", "yield", "residue"});
  SoftConfig out;
  for (const auto& [name, field] : kSoft) out.*field = node.number(name);
  if (out.stiffness && !(*out.stiffness > 0.0)) node.fail("stiffness", "srf-simulator.config.takes_a_number_above_0");
  if (out.core && !(*out.core > 0.0 && *out.core < 1.0)) node.fail("core", "srf-simulator.config.takes_a_number_between_0");
  if (out.yield && !(*out.yield >= 0.0)) node.fail("yield", "srf-simulator.config.takes_a_number_from_0");
  if (out.residue && !(*out.residue >= 0.0 && *out.residue <= 1.0)) node.fail("residue", "srf-simulator.config.takes_a_number_from_0_2");
  return out;
}
Json write_soft(const SoftConfig& soft) {
  Json out = Json::object();
  for (const auto& [name, field] : kSoft) put(out, name, soft.*field);
  return out;
}

LimpConfig read_limp(const ConfigNode& node) {
  node.only({"cell", "stiffness"});
  LimpConfig out;
  out.cell = node.number("cell").value_or(out.cell), out.stiffness = node.number("stiffness").value_or(out.stiffness);
  if (!(out.cell >= 0.005)) node.fail("cell", "srf-simulator.config.takes_a_length_from_5_mm");
  if (!(out.stiffness > 0.0)) node.fail("stiffness", "srf-simulator.config.takes_a_turning_stiffness_above_0");
  return out;
}
Json write_limp(const LimpConfig& limp) {
  Json out = Json::object();
  out["cell"] = limp.cell, out["stiffness"] = limp.stiffness;
  return out;
}

Json write_seed(const Seed& seed) { return seed.number ? Json(static_cast<double>(*seed.number)) : Json("random"); }

const std::vector<std::string> kPartFields{"shape", "size", "radius", "height", "mesh", "scale", "color", "texture", "texture_size", "gloss", "opacity", "contrast", "roughness", "metallic", "emission", "collides", "visible", "sensed", "scanned", "overhead", "density"};

// own = 이 칸의 scale 은 부품의 것 (물건에 바로 적은 모양이면 물건의 것: read_object 가 읽는다)
SolidPart read_part(const ConfigNode& node, bool own) {
  SolidPart part;
  const std::string shape = node.text("shape").value_or("");
  const auto found = std::find_if(kShapes.begin(), kShapes.end(), [&](const auto& entry) { return entry.first == shape; });
  if (found == kShapes.end()) node.fail("shape", "srf-simulator.config.takes_one_of_box_cylinder");
  part.shape = found->second;
  const auto need = [&](const char* key) {
    const auto value = node.number(key);
    if (!value || !(*value > 0.0)) node.fail(key, "srf-simulator.config.needs_above_0", shape.c_str(), std::string(key).c_str());
    return *value;
  };
  const auto unused = [&](std::initializer_list<const char*> keys) {
    for (const char* key : keys) if (node.has(key)) node.fail(key, "srf-simulator.config.does_not_use_this_field", shape.c_str());
  };
  if (own && node.has("scale")) part.scale = need("scale");
  if (part.shape == SolidShape::Box) {
    unused({"radius", "height", "mesh"});
    const auto size = node.numbers("size", 3);
    if (!size || !std::all_of(size->begin(), size->end(), [](double v) { return v > 0.0; })) node.fail("size", "srf-simulator.config.box_needs_x_length_y");
    part.a = (*size)[0] / 2.0, part.b = (*size)[1] / 2.0, part.height = (*size)[2];
  } else if (part.shape == SolidShape::Mesh) {
    unused({"size", "radius", "height"});
    const auto mesh = node.text("mesh");
    if (!mesh) node.fail("mesh", "srf-simulator.config.shape_mesh_needs_a_mesh");
    part.mesh_file = *mesh;
    try {
      part.mesh = load_mesh(part.mesh_file, part.scale);
    } catch (const std::runtime_error& error) {
      node.fail("mesh", error);
    }
    part.a = part.b = part.height = 0.0;
  } else {
    unused({"size", "mesh"});
    part.a = need("radius"), part.b = 0.0;
    if (part.shape == SolidShape::Sphere) unused({"height"}), part.height = 2.0 * part.a;
    else part.height = need("height");
  }
  if (part.shape != SolidShape::Mesh) part.a *= part.scale, part.b *= part.scale, part.height *= part.scale;
  if (const auto color = node.numbers("color", 3)) {
    if (std::any_of(color->begin(), color->end(), [](double v) { return v < 0.0 || v > 2.0; })) node.fail("color", "srf-simulator.config.takes_red_green_blue_from");
    part.color = three(*color);
  }
  if (const auto texture = node.text("texture")) {
    if (!fs::exists(*texture)) node.fail("texture", "srf-simulator.config.no_such_image_file", texture->c_str());
    part.surface.texture = *texture;
  }
  const auto unit = [&](const char* key, double usual, double most = 1.0) {
    const double value = node.number(key).value_or(usual);
    if (value < 0.0 || value > most) node.fail(key, "srf-simulator.config.takes_a_number_from_0_3", static_cast<double>(most));
    return value;
  };
  if (node.has("texture_size")) part.surface.size = need("texture_size");
  part.surface.gloss = unit("gloss", 0.0, 10.0), part.surface.opacity = unit("opacity", 1.0), part.surface.contrast = unit("contrast", 1.0, 10.0);
  if (node.has("roughness")) part.surface.roughness = unit("roughness", 1.0);
  if (node.has("metallic")) part.surface.metallic = unit("metallic", 0.0);
  part.emission = unit("emission", 0.0, 100.0);
  part.collides = node.flag("collides").value_or(part.shape != SolidShape::Mesh);
  if (part.shape == SolidShape::Mesh && part.collides) node.fail("collides", "srf-simulator.config.a_mesh_is_only_drawn");
  part.visible = node.flag("visible").value_or(true), part.sensed = node.flag("sensed").value_or(true);
  if (node.has("density")) {
    if (!part.collides) node.fail("density", "srf-simulator.config.only_a_part_that_collides");
    part.density = need("density");
  }
  part.scan_mesh = node.flag("scanned").value_or(false), part.overhead = node.flag("overhead").value_or(false);
  return part;
}

double tidy(double value) {  // 곱했다 나눈 값의 끝자리: 유효 숫자 열둘까지
  if (value == 0.0) return 0.0;
  const double unit = std::pow(10.0, 11.0 - std::floor(std::log10(std::abs(value))));
  return std::round(value * unit) / unit;
}

void write_part(Json& out, const SolidPart& part, const std::string& mesh_name, const std::string& file, const Paths& paths) {
  out["shape"] = Json(std::find_if(kShapes.begin(), kShapes.end(), [&](const auto& entry) { return entry.second == part.shape; })->first);
  const auto written = [&](double length) { return part.scale == 1.0 ? length : tidy(length / part.scale); };
  switch (part.shape) {
    case SolidShape::Box: out["size"] = list({written(2.0 * part.a), written(2.0 * part.b), written(part.height)}); break;
    case SolidShape::Cylinder:
    case SolidShape::Capsule: out["radius"] = written(part.a), out["height"] = written(part.height); break;
    case SolidShape::Sphere: out["radius"] = written(part.a); break;
    case SolidShape::Mesh: {
      std::string mesh = part.mesh_file;
      if (mesh.empty()) save_obj(*part.mesh, mesh = (fs::path(file).parent_path() / "meshes" / (mesh_name + ".obj")).string());
      out["mesh"] = Json(srf_engine::portable_path(mesh, file, paths));
      break;
    }
  }
  put(out, "scale", part.scale, 1.0);
  const SolidPart usual;
  if (part.color != usual.color) out["color"] = list(part.color);
  if (!part.surface.texture.empty()) out["texture"] = Json(srf_engine::portable_path(texture_path(part.surface.texture), file, paths));
  put(out, "texture_size", part.surface.size, 1.0), put(out, "gloss", part.surface.gloss, 0.0), put(out, "opacity", part.surface.opacity, 1.0);
  put(out, "contrast", part.surface.contrast, 1.0), put(out, "roughness", part.surface.roughness), put(out, "metallic", part.surface.metallic);
  put(out, "emission", part.emission, 0.0), put(out, "collides", part.collides, part.shape != SolidShape::Mesh);
  put(out, "visible", part.visible, true), put(out, "sensed", part.sensed, true), put(out, "scanned", part.scan_mesh, false), put(out, "overhead", part.overhead, false);
  put(out, "density", part.density, 1.0);
}

// extends 를 살려 적는다: 물려받은 파일이 있으면 그것과 다른 칸만
Json inherit(const Json& now, const std::string& source, const Json& base, const std::string& file, const Paths& paths) {
  Json out = Json::object();
  out["extends"] = Json(srf_engine::portable_path(source, file, paths));
  const Json changes = srf_engine::config_changes(base, now);
  for (const auto& [key, value] : changes.as_object()) out[key] = value;
  return out;
}

void refuse_overwrite(const std::string& path, const std::string& base) {
  if (base.empty()) throw i18n::Error("srf-simulator.config.saving_only_the_changes_needs");
  if (fs::weakly_canonical(fs::absolute(path)) == fs::weakly_canonical(fs::absolute(base))) throw i18n::Error("srf-simulator.config.the_changes_cannot_be_written", path.c_str());
}

}  // namespace

LinkConfigs merged(LinkConfigs base, const LinkConfigs& over) {
  for (const auto& [name, link] : over) {
    for (const auto& entry : kLink) if (link.*entry.field) base[name].*entry.field = link.*entry.field;
    if (link.shape) base[name].shape = link.shape;
  }
  return base;
}

Paths with_simulator_package(Paths paths) {
  const std::string data = fs::path(texture_path("x")).parent_path().parent_path().string();
  if (const auto found = paths.packages.find("srf_simulator"); found != paths.packages.end())
    throw i18n::Error("srf-simulator.config.the_package_name_srf_simulator", found->second.c_str());
  paths.packages["srf_simulator"] = data;
  return paths;
}

// ---- 물건 ----

namespace {
const std::vector<std::pair<std::string, JointType>> kJoints{{"fixed", JointType::Fixed}, {"revolute", JointType::Revolute}, {"continuous", JointType::Continuous}, {"prismatic", JointType::Prismatic}};

std::optional<JointConfig> read_joint(const ConfigNode& node) {
  node.only({"type", "axis", "limit", "damping", "friction", "position", "stiffness", "walk"});
  const std::string type = node.text("type").value_or("");
  if (type == "floating") return std::nullopt;  // 안 적은 것과 같다: 자리만 부모 기준이고 안 붙었다
  const auto found = std::find_if(kJoints.begin(), kJoints.end(), [&](const auto& entry) { return entry.first == type; });
  if (found == kJoints.end()) node.fail("type", "srf-simulator.config.takes_one_of_fixed_revolute");
  JointConfig out;
  out.type = found->second;
  if (out.type == JointType::Fixed) {
    for (const char* key : {"axis", "limit", "damping", "friction", "position", "stiffness", "walk"}) if (node.has(key)) node.fail(key, "srf-simulator.config.fixed_does_not_use_this");
    return out;
  }
  if (const auto axis = node.numbers("axis", 3)) out.axis = three(*axis);
  if (std::hypot(out.axis[0], out.axis[1], out.axis[2]) < 1e-6) node.fail("axis", "srf-simulator.config.needs_a_direction");
  const ConfigNode limit = node.map("limit");
  limit.only({"lower", "upper"});
  out.lower = limit.number("lower"), out.upper = limit.number("upper");
  if (out.type == JointType::Continuous) {
    if (out.lower || out.upper) node.fail("limit", "srf-simulator.config.continuous_turns_without_end_with");
  } else if (!out.lower || !out.upper || !(*out.lower < *out.upper)) {
    node.fail("limit", "srf-simulator.config.needs_lower_upper_lower_upper", type.c_str());
  }
  const auto positive = [&](const char* key) {
    const double value = node.number(key).value_or(0.0);
    if (value < 0.0) node.fail(key, "srf-simulator.config.takes_a_number_from_0_4");
    return value;
  };
  out.damping = positive("damping"), out.friction = positive("friction"), out.position = node.number("position").value_or(0.0);
  if (out.lower && (out.position < *out.lower || out.position > *out.upper)) node.fail("position", "srf-simulator.config.outside_the_limit");
  out.stiffness = positive("stiffness");
  const auto cycle = [&](const char* key, const char* length) -> std::optional<CycleConfig> {
    if (!node.has(key)) return std::nullopt;
    const ConfigNode one = node.map(key);
    one.only({length, "positions"});
    CycleConfig value{one.number(length).value_or(1.0), {}};
    if (!(value.length > 0.0)) one.fail(length, "srf-simulator.config.must_be_above_0");
    const Json positions = one.value()["positions"];
    if (positions.is_array()) for (const auto& at : positions.as_array()) if (at.is_number()) value.positions.push_back(at.as_double());
    if (value.positions.empty() || value.positions.size() != positions.as_array().size()) one.fail("positions", "srf-simulator.config.takes_a_list_of_numbers");
    return value;
  };
  out.walk = cycle("walk", "distance");
  return out;
}

Json write_joint(const JointConfig& joint) {
  Json out = Json::object();
  out["type"] = Json(std::find_if(kJoints.begin(), kJoints.end(), [&](const auto& entry) { return entry.second == joint.type; })->first);
  if (joint.type == JointType::Fixed) return out;
  out["axis"] = list(joint.axis);
  if (joint.lower) out["limit"]["lower"] = *joint.lower, out["limit"]["upper"] = *joint.upper;
  put(out, "damping", joint.damping, 0.0), put(out, "friction", joint.friction, 0.0), put(out, "position", joint.position, 0.0), put(out, "stiffness", joint.stiffness, 0.0);
  const auto cycle = [&](const char* key, const char* length, const std::optional<CycleConfig>& value) {
    if (!value) return;
    Json one = Json::object(), positions = Json::array();
    for (const double at : value->positions) positions.push(Json(at));
    one[length] = value->length, one["positions"] = positions;
    out[key] = one;
  };
  cycle("walk", "distance", joint.walk);
  return out;
}

template <class T>
using Names = std::vector<std::pair<std::string, T>>;
const Names<AnimationConfig::Direction> kDirections{{"normal", AnimationConfig::Direction::Normal}, {"reverse", AnimationConfig::Direction::Reverse}, {"alternate", AnimationConfig::Direction::Alternate}, {"alternate-reverse", AnimationConfig::Direction::AlternateReverse}};
const Names<AnimationConfig::FillMode> kFills{{"none", AnimationConfig::FillMode::None}, {"forwards", AnimationConfig::FillMode::Forwards}, {"backwards", AnimationConfig::FillMode::Backwards}, {"both", AnimationConfig::FillMode::Both}};
const Names<bool> kPlays{{"running", true}, {"paused", false}};

AnimationConfig read_animation(const ConfigNode& node, bool jointed) {
  node.only({"keyframes", "duration", "delay", "iteration_count", "direction", "fill_mode", "play_state", "timing_function"});
  AnimationConfig out;
  const auto pick = [&](const char* key, const auto& names, auto& value) {
    const auto text = node.text(key);
    if (!text) return;
    const auto found = std::find_if(names.begin(), names.end(), [&](const auto& one) { return one.first == *text; });
    if (found == names.end()) {
      std::string all;
      for (const auto& one : names) all += (all.empty() ? "" : " · ") + one.first;
      node.fail(key, "srf-simulator.config.takes_one_of", all.c_str());
    }
    value = found->second;
  };
  pick("direction", kDirections, out.direction), pick("fill_mode", kFills, out.fill_mode), pick("play_state", kPlays, out.running);
  out.duration = node.number("duration").value_or(out.duration), out.delay = node.number("delay").value_or(0.0);
  if (!(out.duration > 0.0)) node.fail("duration", "srf-simulator.config.must_be_above_0");
  if (node.value()["iteration_count"].is_string() && node.value()["iteration_count"].as_string() == "infinite") out.iteration_count = std::numeric_limits<double>::infinity();
  else out.iteration_count = node.number("iteration_count").value_or(1.0);
  if (!(out.iteration_count >= 0.0)) node.fail("iteration_count", "srf-simulator.config.takes_a_number_from_0_4");
  const auto curve = [&](const std::string& name) {
    if (!AnimationConfig::eased(name, 0.0)) node.fail("timing_function", "srf-simulator.config.takes_one_of", "linear · ease · ease-in · ease-out · ease-in-out · step-end · cubic-bezier(x1, y1, x2, y2)");
    return name;
  };
  out.timing_function = curve(node.text("timing_function").value_or(out.timing_function));
  const Json& keys = node.value()["keyframes"];
  for (const auto& [name, value] : keys.as_object()) {
    if (value.is_null()) continue;
    AnimationConfig::Keyframe key;
    char sign = 0, more = 0;
    if (name == "to") key.at = 1.0;
    else if (name != "from" && (std::sscanf(name.c_str(), "%lf%c%c", &key.at, &sign, &more) != 2 || sign != '%' || !((key.at /= 100.0) >= 0.0 && key.at <= 1.0))) node.fail("keyframes", "srf-simulator.config.keyframes_take", name.c_str());
    if (const Json& text = value["timing_function"]; !text.is_null()) key.timing_function = curve(text.is_string() ? text.as_string() : text.dump());
    if (jointed) {  // 숫자 하나, 속도 곡선도 적으려면 {position: 숫자, timing_function: …}
      const Json& number = value.is_object() ? value["position"] : value;
      for (const auto& [name_in, _] : value.as_object()) if (name_in != "position" && name_in != "timing_function") node.fail("keyframes", "srf-simulator.config.a_keyframe_takes", name.c_str());
      if (number.is_number()) key.values[""] = number.as_double();
    }
    if (!jointed)
      for (const auto& [track, number] : value.as_object()) {
        if (number.is_null() || track == "timing_function") continue;
        static const std::set<std::string> kTracks{"x", "y", "z", "roll", "pitch", "yaw"};
        if (kTracks.count(track) == 0 || !number.is_number()) node.fail("keyframes", "srf-simulator.config.a_keyframe_takes", name.c_str());
        key.values[track] = number.as_double();
      }
    if (key.values.empty()) node.fail("keyframes", "srf-simulator.config.a_keyframe_takes", name.c_str());
    out.keyframes.push_back(std::move(key));
  }
  if (out.keyframes.empty()) node.fail("keyframes", "srf-simulator.config.needs_a_keyframe");
  std::stable_sort(out.keyframes.begin(), out.keyframes.end(), [](const auto& a, const auto& b) { return a.at < b.at; });
  return out;
}

Json write_animation(const AnimationConfig& animation) {
  const AnimationConfig usual;
  const auto name_of = [](const auto& names, const auto& value) { return Json(std::find_if(names.begin(), names.end(), [&](const auto& one) { return one.second == value; })->first); };
  Json out = Json::object();
  for (const auto& key : animation.keyframes) {
    Json& to = out["keyframes"][key.at == 0.0 ? std::string("from") : key.at == 1.0 ? std::string("to") : Json(key.at * 100.0).dump() + "%"];
    const bool plain = key.timing_function.empty();
    for (const auto& [track, value] : key.values) (!track.empty() ? to[track] : plain ? to : to["position"]) = Json(value);
    if (!plain) to["timing_function"] = Json(key.timing_function);
  }
  out["duration"] = animation.duration;
  put(out, "delay", animation.delay, 0.0);
  if (std::isinf(animation.iteration_count)) out["iteration_count"] = Json("infinite");
  else put(out, "iteration_count", animation.iteration_count, usual.iteration_count);
  if (animation.direction != usual.direction) out["direction"] = name_of(kDirections, animation.direction);
  if (animation.fill_mode != usual.fill_mode) out["fill_mode"] = name_of(kFills, animation.fill_mode);
  if (!animation.running) out["play_state"] = Json("paused");
  if (animation.timing_function != usual.timing_function) out["timing_function"] = Json(animation.timing_function);
  return out;
}

PathConfig read_path(const ConfigNode& node) {
  node.only({"points", "speed", "turn_speed", "stop_distance", "loop", "on"});
  PathConfig out;
  const auto at_least = [&](const char* key, double usual, bool zero) {
    const double value = node.number(key).value_or(usual);
    if (value < 0.0 || (value == 0.0 && !zero)) node.fail(key, zero ? "srf-simulator.config.takes_a_number_from_0_4" : "srf-simulator.config.takes_a_number_above_0_2");
    return value;
  };
  out.speed = at_least("speed", out.speed, false), out.turn_speed = at_least("turn_speed", out.turn_speed, false), out.stop_distance = at_least("stop_distance", out.stop_distance, true);
  out.loop = node.flag("loop").value_or(true), out.on = node.flag("on").value_or(true);
  if (!node.has("points")) return out;
  const Json& points = node.value()["points"];
  if (!points.is_array()) node.fail("points", "srf-simulator.config.takes_x_1_0_y");
  for (const auto& one : points.as_array()) {
    if (!one.is_object()) node.fail("points", "srf-simulator.config.takes_x_1_0_y");
    const ConfigNode point(one, Json(), "path.points");
    point.only({"x", "y", "wait", "reverse"});
    if (!point.has("x") || !point.has("y")) node.fail("points", "srf-simulator.config.every_point_needs_x_and");
    out.points.push_back({*point.number("x"), *point.number("y"), point.number("wait").value_or(0.0), point.flag("reverse").value_or(false)});
    if (out.points.back().wait < 0.0) node.fail("points", "srf-simulator.config.wait_takes_a_number_from");
  }
  return out;
}

Json write_path(const PathConfig& path) {
  const PathConfig usual;
  Json out = Json::object(), points = Json::array();
  for (const auto& point : path.points) {
    Json one = Json::object();
    one["x"] = point.x, one["y"] = point.y;
    put(one, "wait", point.wait, 0.0);
    if (point.reverse) one["reverse"] = true;
    points.push(one);
  }
  out["points"] = points;
  put(out, "speed", path.speed, usual.speed), put(out, "turn_speed", path.turn_speed, usual.turn_speed), put(out, "stop_distance", path.stop_distance, usual.stop_distance);
  if (!path.loop) out["loop"] = false;
  if (!path.on) out["on"] = false;
  return out;
}

// 붙이는 규칙: 움직이는 것에 고정하면 한 몸 (무게가 있다), 고정된 것에 고정하면 세상에 고정, 관절로 움직이는 것은 무게가 있다
void check_joint(const ConfigNode& node, const ObjectConfig& child, const ObjectConfig* parent) {
  const bool moves = child.body_type == BodyType::Dynamic;
  if (parent == nullptr) {
    if (child.joint) node.fail("joint", "srf-simulator.config.an_object_right_under_the");
    return;
  }
  const bool parent_moves = parent->body_type == BodyType::Dynamic;
  if (!child.joint) {
    if (!moves && parent_moves) node.fail("body_type", "srf-simulator.config.moves_join_what_is_inside", parent->name.c_str());
  } else if (child.joint->type == JointType::Fixed) {
    if (moves != parent_moves) node.fail("body_type", parent_moves ? "srf-simulator.config.moves_and_what_is_joined" : "srf-simulator.config.is_fixed_and_so_is", parent->name.c_str());
  } else if (!moves) {
    node.fail("body_type", "srf-simulator.config.what_a_joint_moves_is");
  }
}

ObjectConfig read_object(const ConfigNode& node, const std::string& name, const ObjectConfig* parent);

// 이 물건 기준의 길이를 모두 k 배: 부품, 빛, 안의 물건 (자리까지)
void stretch(ObjectConfig& object, double k) {
  const auto by = [k](double& length) { length = tidy(length * k); };
  for (auto& [name, part] : object.parts) {
    by(part.x), by(part.y), by(part.z0);
    if (part.shape != SolidShape::Mesh) {
      by(part.a), by(part.b), by(part.height), by(part.surface.size);
      continue;
    }
    by(part.scale);  // 메시의 그림은 메시에 붙어 같이 늘어난다
    if (!part.mesh_file.empty()) {
      part.mesh = load_mesh(part.mesh_file, part.scale);
      continue;
    }
    Mesh mesh = *part.mesh;  // 코드가 만든 것
    for (auto& at : mesh.positions) for (auto& value : at) value = static_cast<float>(value * k);
    part.mesh = std::make_shared<const Mesh>(std::move(mesh)), part.scale = 1.0;
  }
  for (auto& light : object.lights) by(light.position.x), by(light.position.y), by(light.position.z), by(light.range);
  for (auto& shape : object.one_of) stretch(shape, k);
  for (auto& child : object.objects) {
    by(child.pose.x), by(child.pose.y), by(child.pose.z);
    if (child.joint && child.joint->type == JointType::Prismatic) {
      if (child.joint->lower) by(*child.joint->lower), by(*child.joint->upper);
      by(child.joint->position);
      if (child.joint->walk) for (auto& at : child.joint->walk->positions) by(at);
      const auto animation = [&](ObjectConfig& shape) { if (shape.animation) for (auto& key : shape.animation->keyframes) for (auto& [_, value] : key.values) by(value); };
      animation(child);
      for (auto& shape : child.one_of) animation(shape);
    }
    if (child.joint && child.joint->walk) by(child.joint->walk->length);  // 걸음 폭
    stretch(child, k);
  }
}
void apply_scale(ObjectConfig& object) {  // 읽은 뒤 한 번: 안쪽부터
  for (auto& child : object.objects) apply_scale(child);
  for (auto& shape : object.one_of) for (auto& child : shape.objects) apply_scale(child);
  if (object.scale != 1.0) stretch(object, object.scale);
}
void take_scale(ObjectConfig& object) {  // 적기 전: 파일의 길이로
  if (object.scale != 1.0) stretch(object, 1.0 / object.scale);
  for (auto& child : object.objects) take_scale(child);
  for (auto& shape : object.one_of) for (auto& child : shape.objects) take_scale(child);
}
ObjectConfig as_written(ObjectConfig object) {
  take_scale(object);
  return object;
}
std::vector<ObjectConfig> as_written(std::vector<ObjectConfig> objects) {
  for (auto& object : objects) take_scale(object);
  return objects;
}
}  // namespace

ObjectConfig ObjectConfig::from(const ConfigNode& node, const std::string& name) {
  ObjectConfig out = read_object(node, name, nullptr);
  apply_scale(out);
  return out;
}

namespace {
const std::vector<std::string> kShapeFields = [] {
  std::vector<std::string> out{"parts", "lights", "contact_shadow", "animation", "objects"};
  out.insert(out.end(), kPartFields.begin(), kPartFields.end());
  return out;
}();

// 로봇 파일에만 있는 칸: 몸을 움직이는 법
const std::vector<std::string> kRobotFields{"body", "drive", "lidar", "imu", "arm", "legs", "fly", "noise", "current_ratio", "command_delay", "status_delay"};

// 모양의 칸만 (kShapeFields)
void read_shape(const ConfigNode& node, ObjectConfig& out) {
  if (node.has("shape")) out.parts.emplace_back("", read_part(node, false));
  else for (const auto& field : kPartFields) if (field != "scale" && node.has(field)) node.fail(field, "srf-simulator.config.needs_a_shape_next_to");
  for (const auto& [part_name, part_node] : node.map("parts").maps()) {
    std::vector<std::string> fields = kPartFields;
    fields.push_back("pose");
    part_node.only(fields);
    SolidPart part = read_part(part_node, true);
    const ObjectPose at = read_pose(part_node.map("pose"), {"x", "y", "z", "pitch", "yaw"});
    part.x = at.x, part.y = at.y, part.z0 = at.z, part.pitch = at.pitch, part.yaw = at.yaw;
    out.parts.emplace_back(part_name, part);
  }
  for (const auto& [light_name, light] : node.map("lights").maps()) {
    light.only({"position", "color", "intensity", "range"});
    Light value;
    const auto at = light.numbers("position", 3).value_or(std::vector<double>{0.0, 0.0, 0.0});
    value.position = {at[0], at[1], at[2]};
    if (const auto color = light.numbers("color", 3)) value.color = three(*color);
    value.intensity = light.number("intensity").value_or(value.intensity), value.range = light.number("range").value_or(value.range);
    out.lights.push_back(value);
  }
  const std::string shadow = node.text("contact_shadow").value_or("footprint");
  if (shadow != "footprint" && shadow != "edge" && shadow != "none") node.fail("contact_shadow", "srf-simulator.config.takes_one_of_footprint_edge");
  out.contact_shadow = shadow == "edge" ? ContactShadow::Edge : shadow == "none" ? ContactShadow::None : ContactShadow::Footprint;
}

ObjectConfig read_object(const ConfigNode& node, const std::string& name, const ObjectConfig* parent) {
  if (node.has("sensor")) node.fail("sensor", "srf-simulator.config.this_field_is_not_supported");
  std::vector<std::string> known{"urdf", "body_type", "pose", "joint", "one_of", "seed", "soft", "limp", "path", "belt", "articulated", "about"};
  for (const auto& field : names(true)) known.push_back(field);
  known.insert(known.end(), kShapeFields.begin(), kShapeFields.end());
  std::vector<std::string> all = known;
  if (node.has("urdf")) all.insert(all.end(), kRobotFields.begin(), kRobotFields.end());  // 로봇 파일의 몸
  node.only(all);

  ObjectConfig out;
  out.name = name;
  if (name.empty() || name.find('/') != std::string::npos) node.fail("", "srf-simulator.config.the_name_of_an_object");
  for (const auto& file : node.inherited()) out.files.push_back(stem(file)), out.source = file;
  const ConfigNode about = node.map("about");
  about.only({"source", "license"});
  out.about = {about.text("source").value_or(""), about.text("license").value_or("")};
  if (const auto urdf = node.text("urdf")) {
    for (const auto& field : known) if (field != "urdf" && field != "pose" && field != "body_type" && field != "objects" && field != "about" && node.has(field)) node.fail(field, "srf-simulator.config.cannot_stand_next_to_urdf");
    if (parent != nullptr) node.fail("urdf", "srf-simulator.config.a_urdf_inside_another_object");
    if (!fs::exists(*urdf)) node.fail("urdf", "srf-simulator.config.no_such_file", urdf->c_str());
    const std::string body = node.text("body_type").value_or("dynamic");  // static = 뿌리 link 를 세상에 고정 (서랍장)
    if (body != "static" && body != "dynamic") node.fail("body_type", "srf-simulator.config.takes_static_or_dynamic");
    out.urdf = *urdf, out.body_type = body == "static" ? BodyType::Static : BodyType::Dynamic;
    out.links = read_links(node.map("objects"), out.urdf);
    out.pose = read_pose(node.map("pose"), {"x", "y", "yaw"});
    return out;
  }
  const ConfigNode inside = node.map("objects");
  const bool group = !node.has("shape") && !node.has("parts") && !inside.maps().empty();  // 모양 없이 안의 물건들만
  const std::string body = node.text("body_type").value_or(group ? "static" : "");
  if (body == "kinematic") node.fail("body_type", "srf-simulator.config.kinematic_is_not_supported_yet");
  if (body != "static" && body != "dynamic") node.fail("body_type", "srf-simulator.config.takes_static_fixed_or_dynamic");
  out.body_type = body == "static" ? BodyType::Static : BodyType::Dynamic;
  out.physics = read_physics(node, name);
  if (out.body_type == BodyType::Dynamic && !out.physics.mass) node.fail("mass", "srf-simulator.config.dynamic_needs_mass_kg");
  if (out.body_type == BodyType::Static)
    for (const char* key : {"mass", "grip_friction", "grip_stiffness"}) if (node.has(key)) node.fail(key, "srf-simulator.config.static_does_not_use_this");
  for (const auto& field : names(true))
    if (node.has(field)) out.from_file[field] = file_name(node.file(field));
  out.pose = read_pose(node.map("pose"));
  if (out.body_type == BodyType::Static && (out.pose.roll != 0.0 || out.pose.pitch != 0.0)) node.fail("pose", "srf-simulator.config.static_turns_only_by_yaw");
  out.scale = node.number("scale").value_or(1.0);
  if (!(out.scale > 0.0)) node.fail("scale", "srf-simulator.config.must_be_above_0");
  out.seed = read_seed(node);
  if (out.seed && !node.has("one_of")) {
    node.fail("seed", "srf-simulator.config.works_only_on_an_object");
  }
  read_shape(node, out);
  if (out.parts.empty() && !group) node.fail("", "srf-simulator.config.no_shape_inherit_an_object");
  if (node.has("joint")) out.joint = read_joint(node.map("joint"));
  const auto animation_of = [&](const ConfigNode& shape) -> std::optional<AnimationConfig> {  // 모양마다 다르게 움직일 수 있다
    if (!shape.has("animation")) return std::nullopt;
    const bool jointed = out.joint && out.joint->type != JointType::Fixed;
    if (node.has("path") || node.has("belt") || node.has("soft") || node.has("limp") || (!jointed && (out.body_type == BodyType::Static || parent != nullptr))) shape.fail("animation", "srf-simulator.config.only_a_joint_or_a_dynamic");
    return read_animation(shape.map("animation"), jointed);
  };
  out.animation = animation_of(node);
  for (const auto& [choice_name, choice] : node.map("one_of").maps()) {
    if (choice.has("scale")) choice.fail("scale", "srf-simulator.config.scale_belongs_to_the_object");
    choice.only(kShapeFields);
    ObjectConfig shape;
    shape.name = choice_name;
    const ConfigNode merged = choice.over(node);
    read_shape(merged, shape);
    shape.animation = animation_of(merged);
    if (shape.parts.empty() && merged.map("objects").maps().empty()) choice.fail("", "srf-simulator.config.no_shape_every_part_is");
    out.one_of.push_back(std::move(shape));
  }
  const auto solid = [](const ObjectConfig& shape) { return std::any_of(shape.parts.begin(), shape.parts.end(), [](const auto& part) { return part.second.collides; }); };
  if (out.body_type == BodyType::Dynamic && (!solid(out) || !std::all_of(out.one_of.begin(), out.one_of.end(), solid)))
    node.fail("parts", "srf-simulator.config.dynamic_needs_at_least_one");
  if (node.has("soft")) {
    if (out.body_type == BodyType::Static || out.joint) node.fail("soft", "srf-simulator.config.only_for_a_dynamic_object");
    out.soft = read_soft(node.map("soft"));
  }
  if (node.has("limp")) {
    if (out.body_type == BodyType::Static || out.joint || out.soft) node.fail("limp", "srf-simulator.config.only_for_a_dynamic_object_3");
    const auto drawn = [](const ObjectConfig& shape) { return std::any_of(shape.parts.begin(), shape.parts.end(), [](const auto& part) { return part.second.visible && part.second.shape == SolidShape::Mesh && part.second.mesh; }); };
    if (!drawn(out) || !std::all_of(out.one_of.begin(), out.one_of.end(), drawn)) node.fail("limp", "srf-simulator.config.limp_needs_a_visible_mesh");
    out.limp = read_limp(node.map("limp"));
  }
  out.articulated = node.flag("articulated").value_or(true);
  if (node.has("path")) {
    if (out.body_type == BodyType::Static || parent != nullptr || out.soft || out.limp) node.fail("path", "srf-simulator.config.only_for_a_dynamic_object_2");
    out.path = read_path(node.map("path"));
  }
  if (node.has("belt")) {
    if (!out.joint || out.joint->type != JointType::Prismatic || out.joint->axis != std::array<double, 3>{1.0, 0.0, 0.0}) node.fail("belt", "srf-simulator.config.only_an_object_with_joint");
    const ConfigNode belt = node.map("belt");
    belt.only({"speed", "recycle"});
    out.belt = BeltConfig{belt.number("speed").value_or(BeltConfig{}.speed), belt.flag("recycle").value_or(false)};
  }
  check_joint(node, out, parent);
  for (const auto& [child_name, child] : inside.maps()) out.objects.push_back(read_object(child, child_name, &out));
  const ConfigNode choices = node.map("one_of");
  for (auto& shape : out.one_of) {  // 안의 물건을 고친 모양: 고친 것만 다시 읽는다
    const ConfigNode choice = choices.map(shape.name), touched = choice.map("objects");
    if (!choice.has("objects")) continue;
    shape.own_objects = true;
    for (const auto& [child_name, child] : choice.over(node).map("objects").maps()) {
      const auto same = std::find_if(out.objects.begin(), out.objects.end(), [&, name = child_name](const auto& one) { return one.name == name; });
      shape.objects.push_back(!touched.has(child_name) && same != out.objects.end() ? *same : read_object(child, child_name, &out));
    }
  }
  return out;
}
}  // namespace

ObjectConfig ObjectConfig::load(const std::string& name, const Paths& paths, const Texts& texts) {
  const std::string path = file_of(name, paths);
  ObjectConfig out = from(read(path, paths, texts), stem(path));
  out.source = path, out.packages = paths.packages;
  return out;
}

namespace {
void write_shape(Json& out, const ObjectConfig& object, const std::string& mesh_name, const std::string& file, const Paths& paths) {
  Json parts = Json::object();
  for (const auto& [name, part] : object.parts) {
    if (name.empty()) {
      write_part(out, part, mesh_name, file, paths);
      continue;
    }
    Json one = Json::object();
    write_part(one, part, mesh_name + "_" + name, file, paths);
    if (part.x != 0.0 || part.y != 0.0 || part.z0 != 0.0 || part.pitch != 0.0 || part.yaw != 0.0) one["pose"] = write_pose({part.x, part.y, part.z0, 0.0, part.pitch, part.yaw});
    parts[name] = one;
  }
  if (!parts.as_object().empty()) out["parts"] = parts;
  Json lights = Json::object();
  for (std::size_t i = 0; i < object.lights.size(); ++i) {
    const Light& light = object.lights[i];
    Json one = Json::object();
    one["position"] = list({light.position.x, light.position.y, light.position.z}), one["color"] = list(light.color);
    one["intensity"] = light.intensity, one["range"] = light.range;
    lights["light_" + std::to_string(i + 1)] = one;
  }
  if (!object.lights.empty()) out["lights"] = lights;
  if (object.animation) out["animation"] = write_animation(*object.animation);
  if (object.contact_shadow != ContactShadow::Footprint) out["contact_shadow"] = Json(object.contact_shadow == ContactShadow::Edge ? "edge" : "none");
}

Json list_changes(const std::vector<ObjectConfig>& base, const std::vector<ObjectConfig>& now, const std::string& file, const Paths& paths);

Json object_values(const ObjectConfig& object, const std::string& file, const Paths& paths) {
  Json out = Json::object();
  put(out["about"], "source", object.about.source, {}), put(out["about"], "license", object.about.license, {});
  if (object.about == AboutConfig{}) out = Json::object();
  if (!object.urdf.empty()) {
    out["urdf"] = Json(srf_engine::portable_path(object.urdf, file, paths));
    if (object.body_type == BodyType::Static) out["body_type"] = Json("static");
    if (!(object.pose == ObjectPose{})) out["pose"] = write_pose(object.pose);
    if (const Json links = write_links(object.links); !links.as_object().empty()) out["objects"] = links;
    return out;
  }
  out["body_type"] = Json(object.body_type == BodyType::Static ? "static" : "dynamic");
  write_physics(out, object.physics);
  if (object.seed) out["seed"] = write_seed(*object.seed);
  if (object.soft) out["soft"] = write_soft(*object.soft);
  if (object.limp) out["limp"] = write_limp(*object.limp);
  Json base = Json::object();
  write_shape(base, object, object.name, file, paths);
  for (const auto& [key, value] : base.as_object()) out[key] = value;
  if (object.scale != 1.0) out["scale"] = object.scale;
  for (const auto& shape : object.one_of) {
    Json one = Json::object();
    write_shape(one, shape, object.name + "_" + shape.name, file, paths);
    Json changes = srf_engine::config_changes(base, one);
    if (shape.own_objects) if (const Json objects = list_changes(object.objects, shape.objects, file, paths); !objects.as_object().empty()) changes["objects"] = objects;
    out["one_of"][shape.name] = changes;
  }
  if (!(object.pose == ObjectPose{})) out["pose"] = write_pose(object.pose);
  if (object.joint) out["joint"] = write_joint(*object.joint);
  if (!object.articulated) out["articulated"] = false;
  if (object.path) out["path"] = write_path(*object.path);
  if (object.belt) out["belt"]["speed"] = object.belt->speed, out["belt"]["recycle"] = object.belt->recycle;
  return out;
}

const ObjectConfig* named(const std::vector<ObjectConfig>& objects, const std::string& name) {
  const auto found = std::find_if(objects.begin(), objects.end(), [&](const auto& object) { return object.name == name; });
  return found == objects.end() ? nullptr : &*found;
}

// 여기부터 Json ObjectConfig::to_json 까지는 as_written 을 거친 것만 받는다
Json object_changes(const ObjectConfig& base, const ObjectConfig& now, const std::string& file, const Paths& paths);
Json whole(const ObjectConfig& object, const std::string& file, const Paths& paths);

// 견주려고 펼친 것: 안의 물건들의 모든 칸
Json spread(const std::vector<ObjectConfig>& objects, const std::string& file, const Paths& paths) {
  Json out = Json::object();
  for (const auto& object : objects) {
    out[object.name] = object_values(object, file, paths);
    if (!object.objects.empty()) out[object.name]["objects"] = spread(object.objects, file, paths);
  }
  return out;
}

// one_of 한 칸에서 빠진 값은 "one_of 밖의 모양과 같다" 는 뜻이다: 물려받은 one_of 가 그 칸을 덮고 있으면 같은 값이라도 적는다
Json over_inherited(const Json& inherited, Json one, const Json& shape) {
  for (const auto& [key, value] : inherited.as_object()) {
    if (!shape.contains(key)) continue;
    if (value.is_object() && shape[key].is_object()) {
      const Json inner = over_inherited(value, one.contains(key) ? one[key] : Json::object(), shape[key]);
      if (!inner.as_object().empty()) one[key] = inner;
    } else if (!one.contains(key)) {
      one[key] = shape[key];
    }
  }
  return one;
}

// base 의 물건들을 now 로 만들려면: 바뀐 것, 더한 것, 뺀 것 (null)
Json list_changes(const std::vector<ObjectConfig>& base, const std::vector<ObjectConfig>& now, const std::string& file, const Paths& paths) {
  Json out = Json::object();
  for (const auto& object : now) {
    const ObjectConfig* before = named(base, object.name);
    if (before == nullptr) out[object.name] = whole(object, file, paths);
    else if (const Json changes = object_changes(*before, object, file, paths); !changes.as_object().empty()) out[object.name] = changes;
  }
  for (const auto& object : base) if (named(now, object.name) == nullptr) out[object.name] = Json();
  return out;
}

// 줄인 글 (extends) 끼리가 아니라 펼친 값끼리 견준다: 밑에서 덮은 값을 물건 파일의 값으로 되돌린 것도 값으로 적힌다
Json object_changes(const ObjectConfig& base, const ObjectConfig& now, const std::string& file, const Paths& paths) {
  Json out = Json::object(), under = object_values(base, file, paths);
  std::vector<ObjectConfig> inside = base.objects;
  if (!now.source.empty() && now.source != base.source) {  // 다른 물건 파일로 바꿨다: 그 파일이 base 위에 덮인다
    const ObjectConfig file_object = as_written(ObjectConfig::load(now.source, paths));
    out["extends"] = Json(srf_engine::portable_path(now.source, file, paths));
    under = srf_engine::yaml::merge(under, object_values(file_object, file, paths));
    for (const auto& object : file_object.objects) {
      std::erase_if(inside, [&](const auto& other) { return other.name == object.name; });
      inside.push_back(object);
    }
  }
  Json values = object_values(now, file, paths);
  for (const auto& shape : now.one_of) {
    if (!under.contains("one_of") || !under["one_of"].contains(shape.name)) continue;
    Json whole = Json::object();
    write_shape(whole, shape, now.name + "_" + shape.name, file, paths);
    if (under["one_of"][shape.name].contains("objects")) whole["objects"] = spread(shape.own_objects ? shape.objects : now.objects, file, paths);
    values["one_of"][shape.name] = over_inherited(under["one_of"][shape.name], values["one_of"][shape.name], whole);
  }
  const Json changes = srf_engine::config_changes(under, values);
  for (const auto& [key, value] : changes.as_object()) out[key] = value;
  if (const Json children = list_changes(inside, now.objects, file, paths); !children.as_object().empty()) out["objects"] = children;
  return out;
}

Json whole(const ObjectConfig& object, const std::string& file, const Paths& paths) {
  Json out = Json::object();
  if (object.source.empty()) {
    out = object_values(object, file, paths);
    if (!object.objects.empty()) out["objects"] = list_changes({}, object.objects, file, paths);
    return out;
  }
  out["extends"] = Json(srf_engine::portable_path(object.source, file, paths));
  const Json changes = object_changes(as_written(ObjectConfig::load(object.source, paths)), object, file, paths);
  for (const auto& [key, value] : changes.as_object()) out[key] = value;
  return out;
}
}  // namespace

Json ObjectConfig::to_json(const std::string& file, const Paths& paths) const { return whole(as_written(*this), file, paths); }

void ObjectConfig::save(const std::string& path, const Paths& paths) const {
  const ObjectConfig object = as_written(*this);
  Json out = object_values(object, path, paths);
  if (!objects.empty()) out["objects"] = list_changes({}, object.objects, path, paths);
  srf_engine::yaml::save_update(out, path, "");
}

void ObjectConfig::save_changes(const std::string& path, const std::string& base, const Paths& paths) const {
  refuse_overwrite(path, base);
  ObjectConfig now = *this;
  now.source = base;
  srf_engine::yaml::save_update(now.to_json(path, paths), path, opened_changes(path, base, paths));
}

// ---- 물성 ----

namespace {
Json physics_values(const PhysicsConfig& config) {
  Json out = Json::object(), objects = Json::object();
  if (config.ground != SurfacePhysics{}) out["ground"] = write_surface(config.ground);
  for (const auto& [name, physics] : config.objects) {
    Json one = Json::object();
    write_physics(one, physics);
    objects[name] = one;
  }
  for (const auto& [name, links] : config.links) if (!links.empty()) objects[name]["objects"] = write_links(links);
  if (!objects.as_object().empty()) out["objects"] = objects;
  for (const auto& [name, physics] : config.robots) if (physics != RobotPhysics{}) write_robot_physics(out["robots"][name], physics);
  for (const auto& [name, links] : config.robot_links) if (!links.empty()) out["robots"][name]["objects"] = write_links(links);
  return out;
}
}  // namespace

PhysicsConfig PhysicsConfig::load(const std::string& path, const Paths& paths, const Texts& texts) {
  const ConfigNode root = read(path, paths, texts);
  root.only({"ground", "objects", "robots"});
  PhysicsConfig out;
  out.path = path;
  root.map("ground").only(names(false));
  out.ground = read_surface(root.map("ground"), "ground");
  for (const auto& [name, node] : root.map("objects").maps()) {
    std::vector<std::string> known = names(true);
    known.push_back("objects");
    node.only(known);
    if (const ObjectPhysics physics = read_physics(node, "objects." + name); physics != ObjectPhysics{}) out.objects[name] = physics;
    if (node.has("objects")) out.links[name] = read_links(node.map("objects"), "");
  }
  for (const auto& [name, node] : root.map("robots").maps()) {
    node.only({"objects", "drive", "current_ratio", "command_delay", "status_delay"}), node.map("drive").only({"left", "right"});
    for (const char* side : {"left", "right"}) node.map("drive").map(side).only({"speed_ratio"});
    if (const RobotPhysics physics = read_robot_physics(node); physics != RobotPhysics{}) out.robots[name] = physics;
    if (node.has("objects")) out.robot_links[name] = read_links(node.map("objects"), "");
  }
  return out;
}

void PhysicsConfig::save(const std::string& file, const std::string& header) const {
  if (header.empty()) srf_engine::yaml::save_update(physics_values(*this), file, opened(path));
  else srf_engine::yaml::save(physics_values(*this), file, header);  // 머리글을 주면 그 파일은 도구의 것이다: 통째로 새로
}

void PhysicsConfig::save_changes(const std::string& file, const std::string& base, const Paths& paths) const {
  refuse_overwrite(file, base);
  srf_engine::yaml::save_update(inherit(physics_values(*this), base, physics_values(load(base, paths)), file, paths), file, opened_changes(file, base, paths));
}

// ---- 월드 ----

namespace {
const std::vector<std::pair<std::string, std::optional<double> LightingConfig::*>> kBrightness{{"key", &LightingConfig::key}, {"fill", &LightingConfig::fill}};
const std::vector<std::pair<std::string, std::optional<std::array<double, 3>> LightingConfig::*>> kLightColors{{"key_direction", &LightingConfig::key_direction},
                                                                                                               {"fill_direction", &LightingConfig::fill_direction},
                                                                                                               {"sky", &LightingConfig::sky},
                                                                                                               {"ground", &LightingConfig::ground},
                                                                                                               {"background", &LightingConfig::background}};
}  // namespace

namespace {
// 숫자 칸의 표: 이름 → 자리, 0 도 되나, 안 적어도 되나 (0 이거나 처음 값)
template <class T>
struct Entry {
  const char* name;
  double T::*field;
  enum Kind { Positive, Zero, Optional, Any } kind = Positive;
};
template <class T>
using Entries = std::vector<Entry<T>>;
const Entries<BodyConfig> kBody{{"radius", &BodyConfig::radius}, {"height", &BodyConfig::height}, {"friction", &BodyConfig::friction, Entry<BodyConfig>::Optional},
                                {"joint_damping", &BodyConfig::joint_damping, Entry<BodyConfig>::Optional}, {"joint_armature", &BodyConfig::joint_armature, Entry<BodyConfig>::Optional}};
const Entries<DriveConfig> kDrive{{"wheel_radius", &DriveConfig::wheel_radius}, {"wheel_separation", &DriveConfig::wheel_separation}, {"tire_friction", &DriveConfig::tire_friction, Entry<DriveConfig>::Optional}};
const Entries<DriveConfig::Rubber> kRubber{{"elasticity", &DriveConfig::Rubber::elasticity}, {"thickness", &DriveConfig::Rubber::thickness}};
const Entries<DriveConfig::Caster> kCaster{{"radius", &DriveConfig::Caster::radius}, {"friction", &DriveConfig::Caster::friction, Entry<DriveConfig::Caster>::Zero}};
const Entries<MotorConfig> kWheelMotor{{"gain", &MotorConfig::gain}, {"max_force", &MotorConfig::max_force}, {"max_speed", &MotorConfig::max_speed, Entry<MotorConfig>::Optional}};
const Entries<MotorConfig> kMotor{{"gain", &MotorConfig::gain}, {"speed_gain", &MotorConfig::speed_gain, Entry<MotorConfig>::Zero}, {"max_force", &MotorConfig::max_force}};
const Entries<LidarConfig> kLidar{{"beams", &LidarConfig::beams}, {"period", &LidarConfig::period}, {"min_range", &LidarConfig::min_range, Entry<LidarConfig>::Zero}, {"max_range", &LidarConfig::max_range}};
const Entries<ImuConfig> kImu{{"period", &ImuConfig::period}};
const Entries<ArmConfig> kArm{{"profile_speed", &ArmConfig::profile_speed}, {"profile_acceleration", &ArmConfig::profile_acceleration}, {"hand_speed", &ArmConfig::hand_speed}};
const Entries<GripperConfig> kGripper{{"hand_speed", &GripperConfig::hand_speed}};
const Entries<GripperConfig> kPad{{"x", &GripperConfig::pad_x, Entry<GripperConfig>::Any}, {"friction", &GripperConfig::pad_friction}, {"twist_friction", &GripperConfig::pad_twist_friction, Entry<GripperConfig>::Zero},
                                  {"contact_time", &GripperConfig::pad_contact_time}};
const Entries<FlyConfig> kFly{{"altitude", &FlyConfig::altitude, Entry<FlyConfig>::Zero}, {"max_altitude", &FlyConfig::max_altitude}, {"climb_speed", &FlyConfig::climb_speed},
                              {"response_time", &FlyConfig::response_time}, {"odom_period", &FlyConfig::odom_period}};
const Entries<NoiseConfig> kNoise = [] {
  Entries<NoiseConfig> out{{"wheel_spread", &NoiseConfig::wheel_spread}, {"left_wheel_scale", &NoiseConfig::left_wheel_scale}, {"right_wheel_scale", &NoiseConfig::right_wheel_scale}, {"encoder_ticks", &NoiseConfig::encoder_ticks},
                           {"gyro_spread", &NoiseConfig::gyro_spread}, {"gyro_bias", &NoiseConfig::gyro_bias}, {"gyro_walk", &NoiseConfig::gyro_walk}, {"accel_spread", &NoiseConfig::accel_spread}, {"accel_bias", &NoiseConfig::accel_bias},
                           {"lidar_spread", &NoiseConfig::lidar_spread}, {"lidar_dropout", &NoiseConfig::lidar_dropout}, {"speed_spread", &NoiseConfig::speed_spread}, {"speed_scale", &NoiseConfig::speed_scale}};
  for (auto& entry : out) entry.kind = Entry<NoiseConfig>::Any;
  return out;
}();

template <class T>
std::vector<std::string> names_of(const Entries<T>& entries, std::vector<std::string> more = {}) {
  for (const auto& entry : entries) more.push_back(entry.name);
  return more;
}
template <class T>
void read_entries(const ConfigNode& node, const Entries<T>& entries, T& out) {
  using Kind = typename Entry<T>::Kind;
  for (const auto& entry : entries) {
    const auto value = node.number(entry.name);
    if (!value && (entry.kind == Kind::Positive || entry.kind == Kind::Zero)) node.fail(entry.name, "srf-simulator.config.is_missing_for_a_provided");
    if (!value) continue;
    if (entry.kind != Kind::Any && (*value < 0.0 || (entry.kind == Kind::Positive && *value == 0.0))) node.fail(entry.name, entry.kind == Kind::Positive ? "srf-simulator.config.must_be_above_0" : "srf-simulator.config.must_be_0_or_more");
    out.*entry.field = *value;
  }
}
template <class T>
void write_entries(Json& out, const Entries<T>& entries, const T& value) {
  static const T usual{};
  for (const auto& entry : entries)
    if (entry.kind == Entry<T>::Positive || entry.kind == Entry<T>::Zero || value.*entry.field != usual.*entry.field) out[entry.name] = value.*entry.field;
}

RobotConfig read_robot(const ConfigNode& node, const std::string& name, const Paths& paths) {
  if (!node.has("urdf")) node.fail("urdf", "srf-simulator.config.is_missing_for_a_provided");
  RobotConfig out;
  out.name = name;
  out.object = ObjectConfig::from(node, name), out.object.packages = paths.packages;
  const std::string& urdf = out.object.urdf;
  std::set<std::string> links, joints;
  std::ifstream stream(urdf);
  std::stringstream text;
  text << stream.rdbuf();
  const auto description = srf_engine::parse_urdf(text.str());
  for (const auto& link : description.links) links.insert(link.name);
  for (const auto& joint : description.joints) if (joint.movable()) joints.insert(joint.name);
  const auto known = [](const ConfigNode& at, const char* key, const std::string& name, const std::set<std::string>& all, const char* format) {
    if (all.count(name) > 0) return;
    std::string list;
    for (const auto& one : all) list += " " + one;
    at.fail(key, format, name.c_str(), list.c_str());
  };
  const auto link_of = [&](const ConfigNode& at, const char* key) {
    const auto name = at.text(key);
    if (!name) at.fail(key, "srf-simulator.config.takes_the_name_of_a");
    known(at, key, *name, links, "srf-simulator.config.the_urdf_has_no_such_link_known");
    return *name;
  };
  if (node.has("body")) {
    const ConfigNode body = node.map("body");
    body.only(names_of(kBody, {"link", "center_of_mass"}));
    read_entries(body, kBody, out.body);
    if (body.has("link")) out.body.link = link_of(body, "link");
    if (const auto at = body.numbers("center_of_mass", 3)) out.body.center_of_mass = three(*at);
    if (out.body.center_of_mass && out.body.link.empty()) body.fail("link", "srf-simulator.config.center_of_mass_needs_the");
  }
  if (node.has("drive")) {
    const ConfigNode drive = node.map("drive");
    drive.only(names_of(kDrive, {"left", "right", "motor", "tire", "casters"}));
    for (const auto& [side, to] : {std::pair{"left", &out.left}, std::pair{"right", &out.right}}) {
      const ConfigNode wheel = drive.map(side);
      wheel.only({"link", "speed_ratio"});
      *to = link_of(wheel, "link");
      Json link = Json::object();
      link[*to]["joint"] = Json::object();
      (void)read_links(ConfigNode(link, Json(), node.file() + ": drive." + side), urdf);  // 관절로 움직이는 link 인가
    }
    if (out.left == out.right) drive.fail("right", "srf-simulator.config.both_wheels_are_the_same", out.left.c_str());
    out.drive.emplace();
    read_entries(drive, kDrive, *out.drive);
    if (drive.has("tire")) {
      drive.map("tire").only(names_of(kRubber));
      read_entries(drive.map("tire"), kRubber, out.drive->tire.emplace());
    }
    drive.map("motor").only(names_of(kWheelMotor));
    read_entries(drive.map("motor"), kWheelMotor, out.drive->motor);
    for (const auto& [name, caster] : drive.map("casters").maps()) {
      known(drive, "casters", name, links, "srf-simulator.config.the_urdf_has_no_such_link_known");
      caster.only(names_of(kCaster));
      read_entries(caster, kCaster, out.drive->casters[name]);
    }
  }
  if (node.has("lidar")) {
    const ConfigNode lidar = node.map("lidar");
    lidar.only(names_of(kLidar, {"link"}));
    out.lidar.emplace();
    out.lidar->link = link_of(lidar, "link");
    read_entries(lidar, kLidar, *out.lidar);
  }
  if (node.has("imu")) {
    const ConfigNode imu = node.map("imu");
    imu.only(names_of(kImu, {"link"}));
    out.imu.emplace();
    out.imu->link = link_of(imu, "link");
    read_entries(imu, kImu, *out.imu);
  }
  const auto read_arm = [&](const char* key, std::optional<ArmConfig>& to) {
    if (!node.has(key)) return;
    const ConfigNode arm = node.map(key);
    arm.only(names_of(kArm, {"joints", "tool", "srdf", "gripper"}));
    to.emplace();
    read_entries(arm, kArm, *to);
    to->tool = &to == &out.legs && !arm.has("tool") ? out.body.link : link_of(arm, "tool");
    to->srdf = arm.text("srdf").value_or("");
    if (!to->srdf.empty() && !fs::exists(to->srdf)) arm.fail("srdf", "srf-simulator.config.no_such_file", to->srdf.c_str());
    for (const auto& [name, joint] : arm.map("joints").maps()) {
      known(arm, "joints", name, joints, "srf-simulator.config.the_urdf_has_no_such_joint_known");
      joint.only(names_of(kMotor, {"armature"}));
      auto& motor = to->joints.emplace_back(name, MotorConfig{}).second;
      read_entries(joint, kMotor, motor);
      motor.armature = joint.number("armature");
    }
    if (to->joints.empty()) arm.fail("joints", "srf-simulator.config.takes_at_least_one_joint");
    if (arm.has("gripper")) {
      const ConfigNode gripper = arm.map("gripper"), pad = gripper.map("pad");
      gripper.only(names_of(kGripper, {"left", "right", "motor", "pad"}));
      auto& hand = to->gripper.emplace();
      for (const auto& [side, to] : {std::pair{"left", &hand.left}, std::pair{"right", &hand.right}}) gripper.map(side).only({"link"}), *to = link_of(gripper.map(side), "link");
      read_entries(gripper, kGripper, hand);
      gripper.map("motor").only(names_of(kMotor));
      read_entries(gripper.map("motor"), kMotor, hand.motor);
      pad.only(names_of(kPad, {"size"}));
      const auto size = pad.numbers("size", 3);
      if (!size) pad.fail("size", "srf-simulator.config.takes_length_thickness_height_in");
      hand.pad_size = three(*size);
      read_entries(pad, kPad, hand);
    }
  };
  read_arm("arm", out.arm), read_arm("legs", out.legs);
  if (out.legs && (out.drive || out.arm)) node.fail("legs", "srf-simulator.config.cannot_stand_next_to_drive");
  if (node.has("fly")) {
    if (out.drive || out.arm || out.legs) node.fail("fly", "srf-simulator.config.cannot_stand_next_to_drive");
    const ConfigNode fly = node.map("fly");
    fly.only(names_of(kFly));
    out.fly.emplace();
    read_entries(fly, kFly, *out.fly);
  }
  node.map("noise").only(names_of(kNoise));
  read_entries(node.map("noise"), kNoise, out.noise);
  out.physics = read_robot_physics(node);
  if (!out.drive && !out.arm && !out.legs && !out.fly) node.fail("", "srf-simulator.config.needs_drive_arm_or_fly");
  return out;
}

Json robot_values(const RobotConfig& robot, const std::string& file, const Paths& paths) {
  Json out = object_values(robot.object, file, paths);
  if (robot.body != BodyConfig{}) {
    Json& body = out["body"];
    write_entries(body, kBody, robot.body);
    if (!robot.body.link.empty()) body["link"] = Json(robot.body.link);
    if (robot.body.center_of_mass) body["center_of_mass"] = list(*robot.body.center_of_mass);
  }
  if (robot.drive) {
    Json& drive = out["drive"];
    drive["left"]["link"] = Json(robot.left), drive["right"]["link"] = Json(robot.right);
    write_entries(drive, kDrive, *robot.drive);
    write_entries(drive["motor"], kWheelMotor, robot.drive->motor);
    if (robot.drive->tire) write_entries(drive["tire"], kRubber, *robot.drive->tire);
    for (const auto& [name, caster] : robot.drive->casters) write_entries(drive["casters"][name], kCaster, caster);
  }
  if (robot.lidar) out["lidar"]["link"] = Json(robot.lidar->link), write_entries(out["lidar"], kLidar, *robot.lidar);
  if (robot.imu) out["imu"]["link"] = Json(robot.imu->link), write_entries(out["imu"], kImu, *robot.imu);
  for (const auto& [key, group] : {std::pair{"arm", &robot.arm}, std::pair{"legs", &robot.legs}}) {
    if (!*group) continue;
    const ArmConfig& from = **group;
    Json& arm = out[key];
    for (const auto& [name, motor] : from.joints) write_entries(arm["joints"][name], kMotor, motor), put(arm["joints"][name], "armature", motor.armature);
    write_entries(arm, kArm, from);
    arm["tool"] = Json(from.tool);
    if (!from.srdf.empty()) arm["srdf"] = Json(srf_engine::portable_path(from.srdf, file, paths));
    if (const auto& hand = from.gripper) {
      Json& gripper = arm["gripper"];
      gripper["left"]["link"] = Json(hand->left), gripper["right"]["link"] = Json(hand->right);
      write_entries(gripper, kGripper, *hand), write_entries(gripper["motor"], kMotor, hand->motor);
      gripper["pad"]["size"] = list(hand->pad_size), write_entries(gripper["pad"], kPad, *hand);
    }
  }
  if (robot.fly) write_entries(out["fly"], kFly, *robot.fly);
  if (robot.noise != NoiseConfig{}) write_entries(out["noise"], kNoise, robot.noise);
  write_robot_physics(out, robot.physics);
  return out;
}
}  // namespace

RobotConfig RobotConfig::load(const std::string& name, const Paths& paths) {
  const std::string path = file_of(name, paths);
  RobotConfig out = read_robot(read(path, paths, {}), stem(path), paths);
  out.object.files.push_back(out.name), out.object.source = path;
  return out;
}

bool RobotConfig::same_build(const RobotConfig& other) const {
  return left == other.left && right == other.right && body == other.body && drive == other.drive && lidar == other.lidar && imu == other.imu && arm == other.arm && legs == other.legs && fly == other.fly && noise == other.noise;
}

const std::vector<std::string>& WorldConfig::fields() {
  static const std::vector<std::string> names{"gravity", "seed", "ground", "lighting", "objects", "robots", "one_of"};
  return names;
}

namespace {
// 바닥 · 조명 · 물건 · 로봇. changed: 다른 배치가 적은 칸만 (거기 없는 물건은 base 의 것 그대로다)
void read_scene(const ConfigNode& root, const Paths& paths, WorldConfig& out, const WorldConfig* base = nullptr, const ConfigNode& changed = {}) {
  const ConfigNode ground = root.map("ground"), lighting = root.map("lighting"), touched = changed.map("objects");
  ground.only(names(false));
  out.ground = read_surface(ground, "ground");
  lighting.only({"key", "fill", "key_direction", "fill_direction", "sky", "ground", "background"});
  for (const auto& [name, field] : kBrightness) out.lighting.*field = lighting.number(name);
  for (const auto& [name, field] : kLightColors)
    if (const auto value = lighting.numbers(name, 3)) out.lighting.*field = three(*value);
  for (const auto& [name, node] : root.map("objects").maps()) {
    for (const auto& field : kRobotFields) if (node.has(field)) node.fail(field, "srf-simulator.config.a_robot_goes_under_robots", name.c_str());
    if (const ObjectConfig* same = base != nullptr && !touched.has(name) ? named(base->objects, name) : nullptr) out.objects.push_back(*same);
    else out.objects.push_back(ObjectConfig::from(node, name)), out.objects.back().packages = paths.packages;
  }
  for (const auto& [name, node] : root.map("robots").maps()) {
    if (named(out.objects, name) != nullptr) node.fail("", "srf-simulator.config.an_object_has_this_name", name.c_str());
    out.robots.push_back(read_robot(node, name, paths));
  }
}
}  // namespace

WorldConfig WorldConfig::load(const std::string& name, const Paths& paths, const Texts& texts) {
  const std::string path = file_of(name, paths);
  const ConfigNode root = read(path, paths, texts);
  root.only(fields());
  WorldConfig out;
  out.path = path;
  out.gravity = root.number("gravity").value_or(out.gravity);
  if (out.gravity < 0.0 || out.gravity > 100.0) root.fail("gravity", "srf-simulator.config.takes_0_to_100_m");
  out.seed = read_seed(root);
  read_scene(root, paths, out);
  std::vector<WorldConfig> others;
  for (const auto& [choice_name, choice] : root.map("one_of").maps()) {
    choice.only({"objects", "ground", "lighting", "robots"});
    const ConfigNode moved = choice.map("robots");  // 로봇은 모든 배치에 있다: 자리만 다르다
    const Json given = moved.value();
    for (const auto& [robot, value] : given.as_object()) {
      if (value.is_null() || !root.map("robots").has(robot)) moved.fail(robot, "srf-simulator.config.robots_are_the_same_in");
      moved.map(robot).only({"pose"});
    }
    WorldConfig other;
    other.path = path, other.gravity = out.gravity, other.seed = out.seed, other.name = choice_name;
    read_scene(choice.over(root), paths, other, &out, choice);
    others.push_back(std::move(other));
  }
  out.one_of = std::move(others);
  return out;
}

std::vector<std::string> WorldConfig::apply(const PhysicsConfig& physics) {
  const std::string from = file_name(physics.path);
  std::vector<std::string> notes;
  const auto cover = [&](auto& now, const auto& over, const auto& fields, const std::string& where, std::map<std::string, std::string>* files) {
    for (const auto& [name, field] : fields) {
      const std::optional<double> value = over.*field;
      if (!value) continue;
      if (now.*field && *(now.*field) != *value) {
        const auto number = [](double v) { std::string t = srf_engine::Json(v).dump(); return t; };
        const std::string before = files != nullptr && files->count(name) > 0 ? " (" + files->at(name) + ")" : "";
        const std::string note = (i18n::tr("srf-simulator.config.changed") + where + "." + name + " " + number(*(now.*field)) + before + " → " + number(*value) + (from.empty() ? "" : " (" + from + ")"));
        if (std::find(notes.begin(), notes.end(), note) == notes.end()) notes.push_back(note);  // 모양마다 든 같은 물건은 한 번만
      }
      now.*field = value;
      if (files != nullptr) (*files)[name] = from;
    }
  };
  cover(ground, physics.ground, kSurface, "ground", nullptr);
  std::set<std::string> used, used_robots;
  // link 마다의 값
  const auto cover_links = [&](ObjectConfig& object, const std::string& full, const std::vector<std::string>& keys, const std::map<std::string, LinkConfigs>& given, std::set<std::string>& seen) {
    LinkConfigs over;
    for (const auto& key : keys) if (const auto found = given.find(key); found != given.end()) over = merged(over, found->second), seen.insert(key);
    for (const auto& [link, value] : over) {
      for (const auto& entry : kLink) {
        const std::optional<double> now = object.links.count(link) > 0 ? object.links.at(link).*entry.field : std::nullopt;
        if (!(value.*entry.field) || now == value.*entry.field) continue;
        notes.push_back(i18n::tr("srf-simulator.config.changed") + full + "/" + link + dotted(entry.path) + " " + (now ? Json(*now).dump() : std::string("(urdf)")) + " → " + Json(*(value.*entry.field)).dump() + (from.empty() ? "" : " (" + from + ")"));
      }
    }
    object.links = merged(object.links, over);
    Json check = Json::object();
    check["objects"] = write_links(object.links);
    (void)read_links(ConfigNode(check["objects"], Json(), from + ": " + full), object.urdf);  // 물성 파일의 link 이름이 이 urdf 에 있는가
  };
  const std::function<void(ObjectConfig&, const std::string&)> visit = [&](ObjectConfig& object, const std::string& above) {
    const std::string full = above + object.name;
    std::vector<std::string> keys = object.files;  // 먼 파일부터, 물건 이름이 마지막 (가까운 것이 이긴다)
    keys.push_back(full);
    if (!object.urdf.empty()) return cover_links(object, full, keys, physics.links, used);
    ObjectPhysics over;
    for (const auto& key : keys)
      if (const auto found = physics.objects.find(key); found != physics.objects.end()) over = merged(over, found->second), used.insert(key);
    if (object.body_type == BodyType::Static && (over.mass || over.grip_friction || over.grip_stiffness)) throw i18n::Error("srf-simulator.config.is_fixed_it_takes_no", from.c_str(), full.c_str());
    cover(static_cast<SurfacePhysics&>(object.physics), static_cast<const SurfacePhysics&>(over), kSurface, full, &object.from_file);
    cover(object.physics, over, kObject, full, &object.from_file);
    for (auto& child : object.objects) visit(child, full + "/");
    for (auto& shape : object.one_of) for (auto& child : shape.objects) visit(child, full + "/");
  };
  for (auto& object : objects) visit(object, "");
  const auto said = notes;  // 다른 배치에도 같은 값을. 덮인 칸은 한 번만 말한다
  for (auto& other : one_of) {
    cover(other.ground, physics.ground, kSurface, "ground", nullptr);
    for (auto& object : other.objects) visit(object, "");
  }
  notes = said;
  for (auto& robot : robots) {
    std::vector<std::string> keys = robot.object.files;
    keys.push_back(robot.name);
    cover_links(robot.object, robot.name, keys, physics.robot_links, used_robots);
    for (const auto& key : keys) {
      const auto found = physics.robots.find(key);
      if (found == physics.robots.end()) continue;
      used_robots.insert(key);
      for (const auto& entry : kRobot) {
        const std::optional<double> value = found->second.*entry.field, now = robot.physics.*entry.field;
        if (!value || now == value) continue;
        notes.push_back(i18n::tr("srf-simulator.config.changed") + ("robots." + robot.name) + dotted(entry.path) + " " + (now ? Json(*now).dump() : std::string(i18n::tr("srf-simulator.config.none"))) + " → " + Json(*value).dump() + (from.empty() ? "" : " (" + from + ")"));
        robot.physics.*entry.field = value;
      }
    }
  }
  for (auto& other : one_of)  // 로봇은 모든 배치가 같다. 자리만 제 것
    for (std::size_t i = 0; i < robots.size() && i < other.robots.size(); ++i) {
      const ObjectPose stays = other.robots[i].object.pose;
      other.robots[i] = robots[i], other.robots[i].object.pose = stays;
    }
  std::set<std::string> given_robots;
  for (const auto& [name, values] : physics.robots) given_robots.insert(name);
  for (const auto& [name, values] : physics.robot_links) given_robots.insert(name);
  for (const auto& name : given_robots)
    if (used_robots.count(name) == 0) notes.push_back(i18n::text("srf-simulator.config.not_used_no_robot_of", from.c_str(), name.c_str()));
  std::set<std::string> given;
  for (const auto& [name, values] : physics.objects) given.insert(name);
  for (const auto& [name, values] : physics.links) given.insert(name);
  for (const auto& name : given)
    if (used.count(name) == 0) notes.push_back(i18n::text("srf-simulator.config.not_used_no_object_of", from.c_str(), name.c_str()));
  return notes;
}

namespace {
Json world_values(const WorldConfig& world, const std::string& file, const Paths& paths) {
  Json out = Json::object(), light = Json::object();
  out["gravity"] = world.gravity;
  if (world.seed) out["seed"] = write_seed(*world.seed);
  if (world.ground != SurfacePhysics{}) out["ground"] = write_surface(world.ground);
  for (const auto& [name, field] : kBrightness) put(light, name, world.lighting.*field);
  for (const auto& [name, field] : kLightColors) if (world.lighting.*field) light[name] = list(*(world.lighting.*field));
  if (!light.as_object().empty()) out["lighting"] = light;
  for (const auto& robot : world.robots) out["robots"][robot.name] = robot_values(robot, file, paths);
  return out;
}
// 다른 배치마다 이 월드에서 다른 칸
Json layouts_of(const WorldConfig& world, const std::string& file, const Paths& paths) {
  Json out = Json::object();
  for (const auto& other : world.one_of) {
    Json one = srf_engine::config_changes(world_values(world, file, paths), world_values(other, file, paths));
    if (const Json changes = list_changes(as_written(world.objects), as_written(other.objects), file, paths); !changes.as_object().empty()) one["objects"] = changes;
    out[other.name] = one;
  }
  return out;
}
}  // namespace

Json WorldConfig::to_json(const std::string& file, const Paths& paths) const {
  Json out = world_values(*this, file, paths);
  for (const auto& robot : robots) {
    if (robot.object.source.empty()) continue;
    // 물려받은 로봇 파일을 남긴다: 물성 파일이 그 이름으로 찾는다
    const RobotConfig base = RobotConfig::load(robot.object.source, paths);
    Json one = Json::object();
    one["extends"] = Json(srf_engine::portable_path(robot.object.source, file, paths));
    out["robots"][robot.name] = srf_engine::yaml::merge(one, srf_engine::config_changes(robot_values(base, file, paths), robot_values(robot, file, paths)));
  }
  if (!objects.empty()) out["objects"] = list_changes({}, as_written(objects), file, paths);
  if (!one_of.empty()) out["one_of"] = layouts_of(*this, file, paths);
  return out;
}

void WorldConfig::save(const std::string& file, const Paths& paths) const { srf_engine::yaml::save_update(to_json(file, paths), file, opened(path)); }

void WorldConfig::save_changes(const std::string& file, const Paths& paths) const {
  refuse_overwrite(file, path);
  const WorldConfig base = load(path, paths);
  Json out = inherit(world_values(*this, file, paths), path, world_values(base, file, paths), file, paths);
  if (const Json changes = list_changes(as_written(base.objects), as_written(objects), file, paths); !changes.as_object().empty()) out["objects"] = changes;
  if (const Json changes = srf_engine::config_changes(layouts_of(base, file, paths), layouts_of(*this, file, paths)); !changes.as_object().empty()) out["one_of"] = changes;  // 돌던 월드에는 고른 배치만 있다: 나머지는 null
  srf_engine::yaml::save_update(out, file, opened_changes(file, path, paths));
}

}  // namespace srf_simulator
