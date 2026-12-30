#include "srf_simulator/robots/urdf_convert.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <optional>
#include <set>
#include <sstream>

#include "../mesh/collision_fit.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/mesh/mesh_io.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/objects/solid/texture_path.hpp"
#include "srf_simulator/objects/urdf/urdf_object.hpp"
#include "srf_simulator/render/textures.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"

namespace srf_simulator::robots {

namespace fs = std::filesystem;
namespace i18n = srf_engine::i18n;
namespace math = srf_engine::math;
using srf_engine::Json;
using srf_engine::msgs::Transform;

namespace {
double tidy(double value) { return std::round(value * 1e6) / 1e6 + 0.0; }
Json list(std::initializer_list<double> values) {
  Json out = Json::array();
  for (const double one : values) out.push(Json(tidy(one)));
  return out;
}
Transform at(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) { return {{xyz[0], xyz[1], xyz[2]}, math::from_rpy(rpy[0], rpy[1], rpy[2])}; }
std::string text_of(const std::string& path) {
  std::ifstream stream(path);
  std::stringstream text;
  text << stream.rdbuf();
  return text.str();
}
std::string plain(std::string name) {  // 물건 · link · 파일의 이름으로 쓸 수 있게
  for (auto& c : name) if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_' && c != '-') c = '_';
  return name.empty() ? "object" : name;
}
std::string free_name(const Json& taken, const std::string& wanted) {
  std::string out = wanted;
  for (int i = 2; taken.contains(out); ++i) out = wanted + "_" + std::to_string(i);
  return out;
}

// ---- URDF → 물건 ----

class Reader {
 public:
  Reader(const std::string& file, fs::path folder, const Packages& packages) : file_(file), folder_(std::move(folder)), packages_(packages), text_(text_of(file)), urdf_(srf_engine::parse_urdf(text_)) {
    std::string why;
    if (mjSpec* spec = read_urdf(file, why, packages); spec != nullptr) {  // 무게 · 감쇠는 MuJoCo 가 읽는다
      for (const auto& link : urdf_.links) if (mjsBody* body = mjs_findBody(spec, link.name.c_str())) mass_[link.name] = body->mass;
      for (const auto& joint : urdf_.joints)
        if (mjsElement* found = mjs_findElement(spec, mjOBJ_JOINT, joint.name.c_str())) damping_[joint.name] = mjs_asJoint(found)->damping, friction_[joint.name] = mjs_asJoint(found)->frictionloss;
      mj_deleteSpec(spec);
    } else {
      note("srf-simulator.urdf_convert.no_masses", why.c_str());
    }
  }
  std::vector<std::string> notes;

  Json object() {
    anchored_ = urdf_.root == "world";
    Lump top;
    take(urdf_.root, transform_of({}), top);
    const bool moves = !anchored_ && (top.mass > 0.0 || !top.corners.empty() || !top.parts.as_object().empty());
    Json out = Json::object();
    finish(top, moves, out);
    out["about"]["source"] = Json(fs::path(file_).filename().string());
    if (text_.find("<mimic") != std::string::npos) note("srf-simulator.urdf_convert.mimic");
    if (fitted_ > 0) note("srf-simulator.urdf_convert.fitted", fitted_);
    if (guessed_ > 0) note("srf-simulator.urdf_convert.guessed", guessed_);
    return out;
  }

 private:
  struct Lump {  // 물건 하나가 될 link 들 (무게 없는 고정 link 는 부모에 붙는다)
    Json parts = Json::object(), objects = Json::object();
    double mass = 0.0;
    bool solid = false;                          // 부딪히는 모양이 있다
    std::vector<std::array<double, 3>> corners;  // 보이는 메시의 삼각형: 충돌 모양이 없을 때 맞춘다
  };

  template <class... Args>
  void note(const char* key, const Args&... args) {
    const std::string line = i18n::text(key, args...);
    if (std::find(notes.begin(), notes.end(), line) == notes.end()) notes.push_back(line);
  }

  void take(const std::string& name, const Transform& here, Lump& into) {
    const auto& link = *urdf_.find_link(name);
    into.mass += mass_[name];
    const auto same = [](const srf_engine::UrdfVisual& a, const srf_engine::UrdfVisual& b) {
      return a.xyz == b.xyz && a.rpy == b.rpy && a.geometry.type == b.geometry.type && a.geometry.size == b.geometry.size && a.geometry.radius == b.geometry.radius && a.geometry.length == b.geometry.length;
    };
    for (const auto& visual : link.visuals) {
      const bool both = visual.geometry.type != srf_engine::UrdfGeometryType::Mesh && std::any_of(link.collisions.begin(), link.collisions.end(), [&](const auto& one) { return same(visual, one); });
      shape(visual, here, plain(name), true, both, into);
    }
    for (const auto& collision : link.collisions)
      if (collision.geometry.type == srf_engine::UrdfGeometryType::Mesh || std::none_of(link.visuals.begin(), link.visuals.end(), [&](const auto& one) { return same(collision, one); }))
        shape(collision, here, plain(name) + "_solid", false, true, into);
    for (const auto& joint : urdf_.joints) {
      if (joint.parent != name) continue;
      const auto child = math::compose(here, at(joint.xyz, joint.rpy));
      if (joint.type == "planar") note("srf-simulator.urdf_convert.planar", joint.name.c_str());
      const bool fixed = !joint.movable() && joint.type != "floating";
      const bool heavy = mass_[joint.child] > 0.0 && !urdf_.find_link(joint.child)->collisions.empty();
      if (fixed && (anchored_ || !heavy || !(into.mass > 0.0 && into.solid))) {
        take(joint.child, child, into);
        continue;
      }
      Lump own;
      take(joint.child, transform_of({}), own);
      Json object = Json::object();
      const ObjectPose pose = pose_of(child);
      for (const auto& [key, value] : {std::pair{"x", pose.x}, {"y", pose.y}, {"z", pose.z}, {"roll", pose.roll}, {"pitch", pose.pitch}, {"yaw", pose.yaw}}) if (tidy(value) != 0.0) object["pose"][key] = tidy(value);
      if (joint.type != "floating") object["joint"] = joined(joint, fixed);
      finish(own, true, object);
      into.objects[plain(joint.child)] = object;
    }
  }

  Json joined(const srf_engine::UrdfJoint& joint, bool fixed) {
    Json out = Json::object();
    out["type"] = Json(fixed ? "fixed" : joint.type);
    if (fixed) return out;
    out["axis"] = list({joint.axis[0], joint.axis[1], joint.axis[2]});
    if (joint.type != "continuous") {
      double lower = joint.lower, upper = joint.upper;
      if (!(lower < upper)) lower = -M_PI, upper = M_PI, note("srf-simulator.urdf_convert.no_limits", joint.name.c_str());
      out["limit"]["lower"] = tidy(lower), out["limit"]["upper"] = tidy(upper);
      if (lower > 0.0 || upper < 0.0) out["position"] = tidy(lower > 0.0 ? lower : upper);
    }
    if (damping_[joint.name] > 0.0) out["damping"] = tidy(damping_[joint.name]);
    if (friction_[joint.name] > 0.0) out["friction"] = tidy(friction_[joint.name]);
    return out;
  }

  void put(Lump& into, const std::string& name, Json part, const std::array<double, 3>& middle, double tall, double pitch, double yaw) {
    for (const auto& [key, value] : {std::pair{"x", middle[0]}, {"y", middle[1]}, {"z", middle[2] - tall / 2.0}, {"pitch", pitch}, {"yaw", yaw}}) if (tidy(value) != 0.0) part["pose"][key] = tidy(value);
    into.parts[free_name(into.parts, name)] = std::move(part);
  }

  void shape(const srf_engine::UrdfVisual& one, const Transform& link, const std::string& name, bool visible, bool collides, Lump& into) {
    using Type = srf_engine::UrdfGeometryType;
    const auto& form = one.geometry;
    if (form.type == Type::None) return;
    const auto here = math::compose(link, at(one.xyz, one.rpy));
    const std::array<double, 3> middle{here.translation.x, here.translation.y, here.translation.z};
    Json part = Json::object();
    if (visible) {
      if (const auto color = urdf_.materials.find(one.material); color != urdf_.materials.end()) {
        part["color"] = list({color->second[0], color->second[1], color->second[2]});
        if (color->second[3] < 1.0) part["opacity"] = tidy(color->second[3]);
      }
      if (!collides && form.type != Type::Mesh) part["collides"] = false;
    } else {
      part["visible"] = false;
    }
    const auto turned = [&](double x, double y, double z) { return math::rotate(here.rotation, srf_engine::msgs::Vector3{x, y, z}); };
    if (form.type == Type::Sphere || form.type == Type::Cylinder) {
      const auto way = turned(0, 0, 1);
      const double flat = std::hypot(way.x, way.y);
      const bool ball = form.type == Type::Sphere;
      part["shape"] = Json(ball ? "sphere" : "cylinder"), part["radius"] = tidy(form.radius);
      if (!ball) part["height"] = tidy(form.length);
      put(into, name, part, middle, ball ? 2.0 * form.radius : form.length, ball ? 0.0 : std::atan2(flat, way.z), ball || flat < 1e-9 ? 0.0 : std::atan2(way.y, way.x));
      into.solid = into.solid || collides;
      return;
    }
    if (form.type == Type::Box) {  // 우리 부품은 yaw 다음 pitch 로만 돈다: 누운 (수평인) 축 하나를 y 로 삼는다
      const std::array<srf_engine::msgs::Vector3, 3> axes{turned(1, 0, 0), turned(0, 1, 0), turned(0, 0, 1)};
      for (const std::size_t y : {1U, 0U, 2U}) {
        if (std::fabs(axes[y].z) > 1e-5) continue;
        std::size_t z = y == 2 ? 0 : 2, x = 3 - y - z;
        const double yaw = std::atan2(-axes[y].x, axes[y].y);
        const double pitch = std::atan2(axes[z].x * std::cos(yaw) + axes[z].y * std::sin(yaw), axes[z].z);
        part["shape"] = Json("box"), part["size"] = list({form.size[x], form.size[y], form.size[z]});
        put(into, name, part, middle, form.size[z], pitch, yaw);
        into.solid = into.solid || collides;
        return;
      }
    }
    // 메시, 또는 비스듬히 구른 상자: 자리를 메시에 굽는다
    Mesh mesh;
    if (form.type == Type::Box) {
      mesh = *grid_box(form.size[0] / 2, form.size[1] / 2, form.size[2] / 2, 10.0);
    } else {
      const std::string path = resolve_package_path(fs::path(file_).parent_path().string(), form.filename, packages_);
      try {
        mesh = *load_mesh(path);
      } catch (const std::exception& error) {
        return note("srf-simulator.urdf_convert.no_mesh", form.filename.c_str(), i18n::local_message(error).c_str());
      }
      for (auto& p : mesh.positions) for (std::size_t i = 0; i < 3; ++i) p[i] *= static_cast<float>(form.scale[i]);
      for (auto& n : mesh.normals) {
        double length = 0.0;
        for (std::size_t i = 0; i < 3; ++i) n[i] /= static_cast<float>(form.scale[i]), length += n[i] * n[i];
        for (auto& v : n) v /= static_cast<float>(std::max(1e-12, std::sqrt(length)));
      }
      if (form.scale[0] * form.scale[1] * form.scale[2] < 0.0) for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) std::swap(mesh.indices[i + 1], mesh.indices[i + 2]);
    }
    for (auto& p : mesh.positions) {
      const auto q = math::apply(here, srf_engine::msgs::Point{p[0], p[1], p[2]});
      p = {static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)};
    }
    for (auto& n : mesh.normals) {
      const auto q = turned(n[0], n[1], n[2]);
      n = {static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)};
    }
    std::vector<std::array<double, 3>> corners;
    for (const auto i : mesh.indices) corners.push_back({mesh.positions[i][0], mesh.positions[i][1], mesh.positions[i][2]});
    if (collides) cover(corners, name + (visible ? "_solid" : ""), into);
    if (!visible) return;
    std::string file = name;
    for (int i = 2; !files_.insert(file).second; ++i) file = name + "_" + std::to_string(i);
    save_obj(mesh, (folder_ / (file + ".obj")).string());
    part["shape"] = Json("mesh"), part["mesh"] = Json("./" + file + ".obj");
    into.parts[free_name(into.parts, name)] = part;
    into.corners.insert(into.corners.end(), corners.begin(), corners.end());
  }

  void cover(const std::vector<std::array<double, 3>>& corners, const std::string& name, Lump& into) {
    if (corners.empty()) return;
    ++fitted_;
    for (const auto& fit : collision::fit_collision(corners).shapes) {
      Json part = Json::object();
      part["visible"] = false;
      const auto axis = static_cast<std::size_t>(fit.axis);
      const auto size = [&](std::size_t i) { return std::max(1e-4, fit.size[i]); };
      if (fit.kind == collision::Fit::Kind::Box) {
        part["shape"] = Json("box"), part["size"] = list({size(0), size(1), size(2)});
        put(into, name, part, fit.center, fit.size[2], 0.0, 0.0);
      } else if (fit.kind == collision::Fit::Kind::Sphere) {
        part["shape"] = Json("sphere"), part["radius"] = tidy(size(0) / 2.0);
        put(into, name, part, fit.center, fit.size[0], 0.0, 0.0);
      } else {
        part["shape"] = Json("cylinder"), part["radius"] = tidy(size((axis + 1) % 3) / 2.0), part["height"] = tidy(size(axis));
        put(into, name, part, fit.center, fit.size[axis], axis == 2 ? 0.0 : M_PI / 2, axis == 1 ? M_PI / 2 : 0.0);
      }
      into.solid = true;
    }
  }

  void finish(Lump& from, bool moves, Json& out) {
    if (moves) {
      if (!from.solid && !from.corners.empty()) cover(from.corners, "solid", from);
      if (!from.solid)  // 보이기만 하는 도형: 부딪히게 한다
        for (auto& [_, part] : from.parts.as_object()) if (part["shape"].as_string() != "mesh" && from.parts[_].contains("collides")) from.parts[_]["collides"] = true, from.solid = true;
      if (!from.solid) {  // 모양 없는 link (관절 둘 사이): 닿지 않을 만큼 작은 공
        Json dot = Json::object();
        dot["shape"] = Json("sphere"), dot["radius"] = 0.001, dot["visible"] = false;
        from.parts[free_name(from.parts, "solid")] = dot;
      }
      if (!(from.mass > 0.0)) from.mass = 0.1, ++guessed_;
      out["mass"] = tidy(std::max(1e-4, from.mass));
    }
    if (moves || !from.parts.as_object().empty()) out["body_type"] = Json(moves ? "dynamic" : "static");
    if (!from.parts.as_object().empty()) out["parts"] = from.parts;
    if (!from.objects.as_object().empty()) out["objects"] = from.objects;
    out["contact_shadow"] = Json("none");
  }

  std::string file_;
  fs::path folder_;
  Packages packages_;
  std::string text_;
  srf_engine::UrdfRobot urdf_;
  std::map<std::string, double> mass_, damping_, friction_;
  std::set<std::string> files_;
  bool anchored_ = false;
  int fitted_ = 0, guessed_ = 0;
};

// ---- 물건 → URDF ----

std::string num(double v) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.6g", std::fabs(v) < 1e-9 ? 0.0 : v);
  return text;
}
std::string origin(const Transform& t) {
  const auto rpy = math::to_rpy(t.rotation);
  return "<origin xyz=\"" + num(t.translation.x) + " " + num(t.translation.y) + " " + num(t.translation.z) + "\" rpy=\"" + num(rpy.roll) + " " + num(rpy.pitch) + " " + num(rpy.yaw) + "\"/>";
}

class Writer {
 public:
  Writer(std::string name, fs::path folder) : name_(std::move(name)), folder_(std::move(folder)) {}
  std::vector<std::string> notes;

  std::string text(const ObjectConfig& top) {
    WorldConfig alone;
    alone.objects = {top};
    alone.objects[0].pose = {};
    World world(alone);
    world.step(0.002);  // 물리 모델을 만든다: 무게 중심과 관성은 거기서 읽는다
    world_ = &world;
    out_ << "<?xml version=\"1.0\"?>\n<!-- Made from an object of srf-simulator -->\n<robot name=\"" << name_ << "\">\n";
    link(top, alone.objects[0].name, "");
    out_ << "</robot>\n";
    return out_.str();
  }

 private:
  void note(const char* key, const std::string& what) {
    const std::string line = i18n::text(key, what.c_str());
    if (std::find(notes.begin(), notes.end(), line) == notes.end()) notes.push_back(line);
  }

  void link(const ObjectConfig& object, const std::string& full, const std::string& parent) {
    const auto* solid = dynamic_cast<const Solid*>(world_->find(full));
    const ObjectConfig& look = object.shape(solid != nullptr ? solid->seed : 0);
    const std::string own = parent.empty() ? name_ : plain(full.substr(full.find('/') + 1));
    out_ << "  <link name=\"" << own << "\">\n";
    if (object.body_type == BodyType::Dynamic && solid != nullptr) inertial(solid->body);
    for (const auto& [part_name, part] : look.parts) shape(part, own + (part_name.empty() ? "" : "_" + plain(part_name)));
    out_ << "  </link>\n";
    if (!parent.empty()) joint(object, own, parent);
    if (object.soft) note("srf-simulator.urdf_convert.no_place_for", full + ": soft");
    if (object.limp) note("srf-simulator.urdf_convert.no_place_for", full + ": limp");
    if (look.animation) note("srf-simulator.urdf_convert.no_place_for", full + ": animation");
    if (object.path) note("srf-simulator.urdf_convert.no_place_for", full + ": path");
    if (object.belt) note("srf-simulator.urdf_convert.no_place_for", full + ": belt");
    if (!look.lights.empty()) note("srf-simulator.urdf_convert.no_place_for", full + ": lights");
    if (object.joint && object.joint->stiffness > 0.0) note("srf-simulator.urdf_convert.no_place_for", full + ": joint.stiffness");
    if (object.joint && object.joint->position != 0.0) note("srf-simulator.urdf_convert.no_place_for", full + ": joint.position");
    for (const auto& child : object.inside(solid != nullptr ? solid->seed : 0)) link(child, full + "/" + child.name, own);
  }

  void joint(const ObjectConfig& object, const std::string& own, const std::string& parent) {
    static const char* const kTypes[] = {"fixed", "revolute", "continuous", "prismatic"};
    const bool loose = !object.joint && object.body_type == BodyType::Dynamic;
    const JointType type = object.joint ? object.joint->type : JointType::Fixed;
    out_ << "  <joint name=\"" << own << "_joint\" type=\"" << (loose ? "floating" : kTypes[static_cast<int>(type)]) << "\">\n    <parent link=\"" << parent << "\"/>\n    <child link=\"" << own << "\"/>\n    " << origin(transform_of(object.pose)) << "\n";
    if (type != JointType::Fixed) {
      const JointConfig& joint = *object.joint;
      const double length = std::hypot(joint.axis[0], joint.axis[1], joint.axis[2]);
      out_ << "    <axis xyz=\"" << num(joint.axis[0] / length) << " " << num(joint.axis[1] / length) << " " << num(joint.axis[2] / length) << "\"/>\n    <limit";
      if (joint.lower) out_ << " lower=\"" << num(*joint.lower) << "\" upper=\"" << num(*joint.upper) << "\"";
      out_ << " effort=\"100\" velocity=\"" << (type == JointType::Prismatic ? 1 : 3) << "\"/>\n";  // URDF 가 꼭 적으라는 칸: 모터가 없는 물건이라 넉넉한 값
      if (joint.damping > 0.0 || joint.friction > 0.0) out_ << "    <dynamics damping=\"" << num(joint.damping) << "\" friction=\"" << num(joint.friction) << "\"/>\n";
    }
    out_ << "  </joint>\n";
  }

  void inertial(const std::string& body) {
    const Physics& physics = *world_->physics();
    const int id = physics.body(body);
    if (id < 0) return;
    const mjModel* m = physics.model();
    const mjtNum *p = m->body_ipos + 3 * id, *q = m->body_iquat + 4 * id, *i = m->body_inertia + 3 * id;
    out_ << "    <inertial>\n      " << origin({{p[0], p[1], p[2]}, {q[1], q[2], q[3], q[0]}}) << "\n      <mass value=\"" << num(m->body_mass[id]) << "\"/>\n      <inertia ixx=\"" << num(i[0]) << "\" ixy=\"0\" ixz=\"0\" iyy=\"" << num(i[1])
         << "\" iyz=\"0\" izz=\"" << num(i[2]) << "\"/>\n    </inertial>\n";
  }

  void shape(const SolidPart& part, const std::string& name) {
    const bool mesh = part.shape == SolidShape::Mesh;
    Transform here{{part.x, part.y, part.z0 + (mesh ? 0.0 : part.height / 2.0)}, math::from_rpy(0.0, part.pitch, part.yaw)};
    std::vector<std::pair<Transform, std::string>> pieces;  // 캡슐은 URDF 에 없다: 원기둥 + 양끝 공
    const std::string radius = "radius=\"" + num(part.a) + "\"";
    switch (part.shape) {
      case SolidShape::Box: pieces.emplace_back(here, "<box size=\"" + num(2 * part.a) + " " + num(2 * part.b) + " " + num(part.height) + "\"/>"); break;
      case SolidShape::Cylinder: pieces.emplace_back(here, "<cylinder " + radius + " length=\"" + num(part.height) + "\"/>"); break;
      case SolidShape::Sphere: pieces.emplace_back(here, "<sphere " + radius + "/>"); break;
      case SolidShape::Capsule: {
        const double body = std::max(0.0, part.height - 2 * part.a);
        pieces.emplace_back(here, "<cylinder " + radius + " length=\"" + num(body) + "\"/>");
        for (const double end : {-body / 2, body / 2}) pieces.emplace_back(math::compose(here, Transform{{0, 0, end}, {0, 0, 0, 1}}), "<sphere " + radius + "/>");
        break;
      }
      case SolidShape::Mesh:
        if (!part.mesh || !part.visible) return;
        fs::create_directories(folder_ / "meshes");
        save_obj(*part.mesh, (folder_ / "meshes" / (name + ".obj")).string());
        pieces.emplace_back(here, "<mesh filename=\"package://" + folder_.filename().string() + "/meshes/" + name + ".obj\"/>");
        break;
    }
    auto color = part.color;
    if (!part.surface.texture.empty()) {  // URDF 에는 색만 있다: 그림의 평균색
      note("srf-simulator.urdf_convert.pictures", name_);
      if (const auto picture = textures::get(texture_path(part.surface.texture)); picture && !picture->rgba.empty()) {
        std::array<double, 3> sum{};
        const std::size_t count = picture->rgba.size() / 4;
        for (std::size_t i = 0; i < count; ++i) for (std::size_t k = 0; k < 3; ++k) sum[k] += picture->rgba[4 * i + k] / 255.0;
        for (std::size_t k = 0; k < 3; ++k) color[k] *= sum[k] / static_cast<double>(count);
      }
    }
    for (const auto& [t, geometry] : pieces) {
      if (part.visible)
        out_ << "    <visual>\n      " << origin(t) << "\n      <geometry>" << geometry << "</geometry>\n      <material name=\"" << name << "\"><color rgba=\"" << num(color[0]) << " " << num(color[1]) << " " << num(color[2]) << " " << num(part.surface.opacity) << "\"/></material>\n    </visual>\n";
      if (part.collides && part.sensed && !mesh) out_ << "    <collision>\n      " << origin(t) << "\n      <geometry>" << geometry << "</geometry>\n    </collision>\n";
    }
  }

  std::string name_;
  fs::path folder_;
  std::ostringstream out_;
  World* world_ = nullptr;
};

void write(const fs::path& path, const std::string& text) {
  std::ofstream stream(path);
  stream << text;
  if (!stream.flush()) throw i18n::Error("srf-simulator.editor.cannot_write", path.c_str());
}
}  // namespace

bool is_urdf(const std::string& path) { return fs::path(path).extension() == ".urdf"; }

UrdfConversion import_urdf(const std::string& urdf, const std::string& folder, const Paths& paths) {
  const std::string wanted = plain(fs::path(urdf).stem().string());
  std::string name = wanted;
  for (int i = 2; fs::exists(fs::path(folder) / name); ++i) name = wanted + "_" + std::to_string(i);
  const fs::path to = fs::path(folder) / name;
  fs::create_directories(to);
  try {
    Reader reader(fs::absolute(urdf).string(), to, paths.packages);
    const Json object = reader.object();
    UrdfConversion out{(to / (name + ".yaml")).string(), std::move(reader.notes)};
    srf_engine::yaml::save(object, out.file, i18n::text("srf-simulator.urdf_convert.header"));
    (void)ObjectConfig::load(out.file, paths);  // 읽히는 것만 남긴다
    return out;
  } catch (...) {
    std::error_code none;
    fs::remove_all(to, none);  // 방금 만든 폴더다
    throw;
  }
}

UrdfConversion export_urdf(const ObjectConfig& object, const std::string& folder) {
  if (!object.urdf.empty()) throw i18n::Error("srf-simulator.urdf_convert.already_urdf", object.urdf.c_str());
  const std::string name = plain(object.name), package = name + "_description";
  const fs::path to = fs::path(folder) / package;
  fs::create_directories(to / "urdf");
  Writer writer(name, to);
  const fs::path file = to / "urdf" / (name + ".urdf");
  write(file, writer.text(object));
  const bool meshes = fs::exists(to / "meshes");
  write(to / "package.xml", "<?xml version=\"1.0\"?>\n<package format=\"3\">\n  <name>" + package + "</name>\n  <version>0.0.1</version>\n  <description>" + name + "</description>\n  <maintainer email=\"todo@todo.todo\">todo</maintainer>\n  <license>TODO</license>\n"
                            "  <buildtool_depend>ament_cmake</buildtool_depend>\n  <export><build_type>ament_cmake</build_type></export>\n</package>\n");
  write(to / "CMakeLists.txt", "cmake_minimum_required(VERSION 3.8)\nproject(" + package + ")\nfind_package(ament_cmake REQUIRED)\ninstall(DIRECTORY urdf" + (meshes ? " meshes" : "") + " DESTINATION share/${PROJECT_NAME})\nament_package()\n");
  return {file.string(), std::move(writer.notes)};
}

}  // namespace srf_simulator::robots
