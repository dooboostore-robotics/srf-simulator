#include "srf_simulator/usd/usd_export.hpp"

#include <QBuffer>
#include <QImage>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <set>

#include "next/load-usd.hh"
#include "next/writer/usdc-writer.hh"
#include "next/writer/usdz-writer.hh"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/i18n/error.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/usd/usd_import.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator {

namespace fs = std::filesystem;
namespace i18n = srf_engine::i18n;
namespace usd = lightusd::next;
using render::Pose;
using render::Vec3;

namespace {
constexpr double kDegrees = 57.29577951308232;

std::string number(double value) {
  if (!std::isfinite(value)) throw i18n::Error("srf-simulator.usd.broken_mesh", "nan");
  char text[32];
  std::snprintf(text, sizeof text, "%.7g", value == 0.0 ? 0.0 : value);
  return text;
}
template <class... Values>
std::string tuple(Values... values) {
  std::string out = "(";
  ((out += number(static_cast<double>(values)) + ", "), ...);
  return out.substr(0, out.size() - 2) + ")";
}
double linear(double shown) {  // 우리 색은 화면의 값, USD 의 색은 빛의 세기
  shown = std::clamp(shown, 0.0, 1.0);
  return shown <= 0.04045 ? shown / 12.92 : std::pow((shown + 0.055) / 1.055, 2.4);
}
std::string color(const render::Color& c, double by = 1.0) { return tuple(linear(c[0]) * by, linear(c[1]) * by, linear(c[2]) * by); }

Pose pose_of(const srf_engine::msgs::Transform& t) {
  const auto& q = t.rotation;
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
  Pose out = n < 1e-12 ? Pose{} : Pose::axis_angle({q.x / n, q.y / n, q.z / n}, 2.0 * std::atan2(n, q.w));
  out.t = {t.translation.x, t.translation.y, t.translation.z};
  return out;
}
std::array<double, 4> turn_of(const Pose& pose) {  // w x y z
  const auto& r = pose.r;
  std::array<double, 4> q{1 + r[0][0] + r[1][1] + r[2][2], 1 + r[0][0] - r[1][1] - r[2][2], 1 - r[0][0] + r[1][1] - r[2][2], 1 - r[0][0] - r[1][1] + r[2][2]};
  const auto most = static_cast<std::size_t>(std::max_element(q.begin(), q.end()) - q.begin());
  const double a = r[2][1] - r[1][2], b = r[0][2] - r[2][0], c = r[1][0] - r[0][1], d = r[1][0] + r[0][1], e = r[0][2] + r[2][0], f = r[2][1] + r[1][2];
  if (most == 0) q = {q[0], a, b, c};
  else if (most == 1) q = {a, q[1], d, e};
  else if (most == 2) q = {b, d, q[2], f};
  else q = {c, e, f, q[3]};
  const double length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (auto& one : q) one /= length;
  return q;
}
std::string turn_text(const Pose& pose) {
  const auto q = turn_of(pose);
  return tuple(q[0], q[1], q[2], q[3]);
}
std::string placed(const Pose& pose) {
  return "double3 xformOp:translate = " + tuple(pose.t.x, pose.t.y, pose.t.z) + "\nquatf xformOp:orient = " + turn_text(pose) +
         "\nuniform token[] xformOpOrder = [\"xformOp:translate\", \"xformOp:orient\"]\n";
}

std::vector<std::uint8_t> bytes_of(const std::string& file) {
  std::ifstream in(file, std::ios::binary);
  if (!in) throw i18n::Error("srf-simulator.usd.no_picture", file.c_str());
  return {std::istreambuf_iterator<char>(in), {}};
}

class Writer {
 public:
  explicit Writer(const std::string& name) : root_(identifier(name)) {}

  void read(const WorldConfig& config) {
    World world(config, robots::make_robot);
    const bool whole = !config.path.empty();
    bool robots = false;
    for (const auto& object : world.objects()) {
      if (const auto* solid = dynamic_cast<const Solid*>(object.get())) add(*solid);
      else robots = true;
    }
    if (robots) world.step(world.physics()->model() != nullptr ? 0.0 : 0.001);  // URDF 의 몸은 첫 걸음에 생긴다. 무게 · 관성 · 충돌 모양은 물리가 읽은 그대로 쓴다
    if (robots) for (const auto& object : world.objects())
      for (const auto& own : config.objects) if (own.name == object->name && !own.urdf.empty()) add_urdf(*object, own, *world.physics());
    if (robots) for (const auto& object : world.objects())
      for (const auto& own : config.robots) if (own.name == object->name) add_urdf(*object, own.object, *world.physics());
    if (body_.empty()) throw i18n::Error("srf-simulator.usd.nothing_to_draw");
    if (whole) body_ += "def Plane \"ground\" (prepend apiSchemas = [\"PhysicsCollisionAPI\"]) {\nuniform token purpose = \"guide\"\nuniform token axis = \"Z\"\ndouble width = 200\ndouble length = 200\n}\n";
    if (whole) body_ += "def PhysicsScene \"physics\" {\nvector3f physics:gravityDirection = (0, 0, -1)\nfloat physics:gravityMagnitude = " + number(config.gravity) + "\n}\n";
    std::string left;
    for (const auto& one : left_out_) left += (left.empty() ? "" : " · ") + one;
    if (!left.empty()) notes.push_back(i18n::text("srf-simulator.usd.left_out", left));
  }
  [[nodiscard]] std::string text() const {
    return "#usda 1.0\n(\ndefaultPrim = \"" + root_ + "\"\nmetersPerUnit = 1\nkilogramsPerUnit = 1\nupAxis = \"Z\"\n)\ndef Xform \"" + root_ + "\"\n{\n" + body_ +
           "def Scope \"looks\"\n{\n" + materials_ + "}\nclass Scope \"shapes\"\n{\n" + shapes_ + "}\n}\n";
  }

  std::map<std::string, std::vector<std::uint8_t>> pictures;  // 묶음 안의 이름 → 내용
  std::vector<std::string> notes;

 private:
  std::string identifier(const std::string& name, std::set<std::string>* used = nullptr) {  // used = 그 안에서만 안 겹치면 되는 이름들
    std::string out;
    for (const char c : name) out += std::isalnum(static_cast<unsigned char>(c)) != 0 ? c : '_';
    if (out.find_first_not_of('_') == std::string::npos) out = "object";
    if (std::isdigit(static_cast<unsigned char>(out[0])) != 0) out = "_" + out;
    std::string free = out;
    for (int i = 2; !(used != nullptr ? *used : names_).insert(free).second; ++i) free = out + "_" + std::to_string(i);
    return free;
  }
  [[nodiscard]] std::string at_root(const std::string& name) const { return "</" + root_ + "/" + name + ">"; }

  std::string mesh(const std::string& name, const render::Instance& instance, const Pose& at, const std::string& texture) {
    return "def Mesh \"" + name + "\" (prepend apiSchemas = [\"MaterialBindingAPI\"]\nprepend references = " + at_root("shapes/" + shape(instance)) + ")\n{\n" + placed(at) + "rel material:binding = " +
           at_root("looks/" + look(instance.material, texture)) + "\n}\n";
  }
  static std::string xform(const std::string& name, const std::vector<std::string>& apis) {
    std::string kinds;
    for (const auto& api : apis) kinds += (kinds.empty() ? "\"" : ", \"") + api + "\"";
    return "def Xform \"" + name + "\"" + (kinds.empty() ? "" : " (prepend apiSchemas = [" + kinds + "])") + "\n{\n";
  }

  void add(const Solid& solid) {
    std::vector<render::Instance> instances;
    std::vector<std::string> textures;
    std::vector<RobotVisual> visuals;
    solid.visuals(visuals);
    for (const auto& visual : visuals) {
      if (visual.decal) continue;  // 그려 넣은 그림자
      render::add_visual_instances({visual}, -1, instances);
      textures.resize(instances.size(), visual.texture);
    }
    const Pose frame = pose_of(solid.frame()), back = frame.inverse();
    const ObjectConfig made = solid.config();
    const auto left = [&](bool any, const char* key) { if (any) left_out_.insert(i18n::text(key)); };
    left(made.path || made.belt || made.shape(solid.seed).animation || (made.joint && made.joint->walk), "srf-simulator.usd.left_motion");
    left(made.soft.has_value() || made.limp.has_value(), "srf-simulator.usd.left_soft"), left(!made.lights.empty(), "srf-simulator.usd.left_lamps"), left(!made.one_of.empty(), "srf-simulator.usd.left_shapes");
    std::vector<std::string> apis;
    std::string inside;
    if (!solid.is_static) {
      apis = {"PhysicsRigidBodyAPI", "PhysicsMassAPI"};
      inside += "float physics:mass = " + number(solid.mass) + "\n";
      if (made.path) inside += "bool physics:kinematicEnabled = 1\n";
    }
    if (made.physics.friction || made.physics.restitution) {
      apis.emplace_back("MaterialBindingAPI");
      inside += "rel material:binding:physics = " + at_root("looks/" + touch(made.physics.friction, made.physics.restitution)) + "\n";
    }
    const std::string name = identifier(solid.name.empty() ? solid.kind() : solid.name);
    prims_[&solid] = name;
    body_ += xform(name, apis) + placed(frame) + inside;
    for (std::size_t i = 0; i < instances.size(); ++i) if (instances[i].mesh && !instances[i].mesh->positions.empty()) body_ += mesh("mesh_" + std::to_string(i + 1), instances[i], back * instances[i].pose, textures[i]);
    int count = 0;
    for (const auto& [part_name, part] : made.parts) if (part.collides && part.shape != SolidShape::Mesh) body_ += collider(part, ++count);
    body_ += "}\n";
    if (made.joint && !solid.is_static && solid.parent() != nullptr) {
      const JointConfig& from = *made.joint;
      Hinge hinge{from.type == JointType::Fixed ? 'f' : from.type == JointType::Prismatic ? 'p' : 'r', {from.axis[0], from.axis[1], from.axis[2]}};
      hinge.lower = from.lower, hinge.upper = from.upper, hinge.damping = from.damping, hinge.stiffness = from.stiffness, hinge.target = from.position;
      const ObjectPose& pose = made.pose;
      body_ += joint(identifier(name + "_joint"), hinge, prims_.at(solid.parent()), name, Pose::translation(pose.x, pose.y, pose.z) * Pose::rpy({0, 0, 0}, {pose.roll, pose.pitch, pose.yaw}));
    }
  }

  // URDF: 관절로 갈라지는 데마다 몸 하나. 굳게 이어진 link 는 그 몸 안의 Xform 으로 남는다 (센서의 자리도 그대로 보인다)
  void add_urdf(const WorldObject& object, const ObjectConfig& config, const Physics& physics) {
    const mjModel* m = physics.model();
    const mjData* d = physics.data();
    const int root = physics.body(object.body);
    if (m == nullptr || root < 0) return;
    const std::string prefix = object.body.substr(0, object.body.size() - srf_engine::parse_urdf(text_of(config.urdf)).root.size());
    std::vector<int> links;  // 부모가 먼저다
    for (int b = root; b < m->nbody; ++b) if (b == root || std::find(links.begin(), links.end(), m->body_parentid[b]) != links.end()) links.push_back(b);
    const auto world_of = [&](const mjtNum* pos, const mjtNum* mat) {
      Pose out;
      out.t = {pos[0], pos[1], pos[2]};
      for (std::size_t i = 0; i < 3; ++i) for (std::size_t j = 0; j < 3; ++j) out.r[i][j] = mat[i * 3 + j];
      return out;
    };
    const auto at_of = [&](int b) { return world_of(d->xpos + 3 * b, d->xmat + 9 * b); };
    const auto carrier = [&](int b) {
      while (b != root && m->body_jntnum[b] == 0) b = m->body_parentid[b];
      return b;
    };
    // 보이는 모양: link 기준의 자리로
    render::RobotMesh look_of(config.urdf, config.packages);
    look_of.hide_link("end_effector_link");
    const auto urdf = srf_engine::parse_urdf(text_of(config.urdf));
    std::vector<render::Instance> instances;
    look_of.add_instances(srf_engine::msgs::Pose2D{}, {}, instances);
    std::map<std::string, std::vector<std::pair<render::Instance, Pose>>> seen;
    std::size_t next = 0;
    for (const auto& link : urdf.links)
      for (const auto& visual : link.visuals) {
        if (visual.geometry.type == srf_engine::UrdfGeometryType::None || link.name == "end_effector_link" || next >= instances.size()) continue;
        seen[link.name].emplace_back(instances[next], look_of.link_pose(link.name, {}, {}).inverse() * instances[next].pose), ++next;
      }

    const std::string name = identifier(object.name);
    std::set<std::string> used;
    std::map<int, std::string> paths;
    body_ += xform(name, {"PhysicsArticulationRootAPI"});
    std::string joints;
    for (const int body : links) {
      if (carrier(body) != body) continue;
      const Pose frame = at_of(body), back = frame.inverse();
      const bool fixed = body == root && object.is_static;
      // 굳게 이어진 link 들의 무게를 하나로
      double mass = 0.0;
      Vec3 center;
      std::array<double, 9> inertia{};
      std::vector<int> own;
      for (const int link : links) if (carrier(link) == body) own.push_back(link);
      for (const int link : own) mass += m->body_mass[link], center = {center.x + m->body_mass[link] * d->xipos[3 * link], center.y + m->body_mass[link] * d->xipos[3 * link + 1], center.z + m->body_mass[link] * d->xipos[3 * link + 2]};
      if (mass > 0.0) center = back.apply({center.x / mass, center.y / mass, center.z / mass});
      for (const int link : own) {
        const Pose turn = back * world_of(d->xipos + 3 * link, d->ximat + 9 * link);
        const std::array<double, 3> off{turn.t.x - center.x, turn.t.y - center.y, turn.t.z - center.z};
        const double far = off[0] * off[0] + off[1] * off[1] + off[2] * off[2];
        for (std::size_t i = 0; i < 3; ++i) for (std::size_t j = 0; j < 3; ++j) {
          for (std::size_t k = 0; k < 3; ++k) inertia[i * 3 + j] += turn.r[i][k] * m->body_inertia[3 * link + static_cast<int>(k)] * turn.r[j][k];
          inertia[i * 3 + j] += m->body_mass[link] * ((i == j ? far : 0.0) - off[i] * off[j]);
        }
      }
      const std::string own_name = identifier(link_name(m, body, prefix), &used);
      paths[body] = name + "/" + own_name;
      std::vector<std::string> apis;
      if (!fixed) apis = {"PhysicsRigidBodyAPI", "PhysicsMassAPI"};
      body_ += xform(own_name, apis) + placed(frame);
      if (!fixed && mass > 0.0) {
        mjtNum values[3], vectors[9], turn[4];
        mju_eig3(values, vectors, turn, inertia.data());
        body_ += "float physics:mass = " + number(mass) + "\npoint3f physics:centerOfMass = " + tuple(center.x, center.y, center.z) + "\nfloat3 physics:diagonalInertia = " + tuple(values[0], values[1], values[2]) +
                 "\nquatf physics:principalAxes = " + tuple(turn[0], turn[1], turn[2], turn[3]) + "\n";
      }
      std::set<std::string> inner;
      for (const int link : own) {
        const std::string full = link_name(m, link, prefix);
        std::string shapes;
        int count = 0;
        for (const auto& [instance, at] : seen[full]) shapes += mesh("mesh_" + std::to_string(++count), instance, at, {});
        count = 0;
        for (int g = 0; g < m->ngeom; ++g) if (m->geom_bodyid[g] == link && (m->geom_contype[g] != 0 || m->geom_conaffinity[g] != 0)) shapes += geom(m, g, ++count);
        if (link == body) body_ += shapes;
        else body_ += xform(identifier(full, &inner), {}) + placed(back * at_of(link)) + shapes + "}\n";
      }
      body_ += "}\n";
      if (body != root) joints += joint_of(m, d, body, identifier(link_name(m, body, prefix) + "_joint", &used), name + "/" + own_name, paths.at(carrier(m->body_parentid[body])), at_of(carrier(m->body_parentid[body])).inverse() * at_of(m->body_parentid[body]));
    }
    body_ += joints + "}\n";
  }

  static std::string text_of(const std::string& file) {
    std::ifstream in(file);
    return {std::istreambuf_iterator<char>(in), {}};
  }
  static std::string link_name(const mjModel* m, int body, const std::string& prefix) { return std::string(mj_id2name(m, mjOBJ_BODY, body)).substr(prefix.size()); }

  std::string joint_of(const mjModel* m, const mjData* d, int body, const std::string& name, const std::string& path, const std::string& parent, const Pose& parent_in_carrier) {
    const int id = m->body_jntadr[body];
    const mjtNum *p = m->body_pos + 3 * body, *q = m->body_quat + 4 * body, *axis = m->jnt_axis + 3 * id;
    Hinge hinge{m->jnt_type[id] == mjJNT_SLIDE ? 'p' : 'r', {axis[0], axis[1], axis[2]}};
    Pose rest = parent_in_carrier * pose_of(srf_engine::msgs::Transform{{p[0], p[1], p[2]}, {q[1], q[2], q[3], q[0]}});
    const double ref = m->qpos0[m->jnt_qposadr[id]];  // 모델은 이만큼 간 자리에 놓여 있다
    rest = rest * (hinge.kind == 'p' ? Pose::translation(-ref * axis[0], -ref * axis[1], -ref * axis[2]) : Pose::axis_angle({axis[0], axis[1], axis[2]}, -ref));
    if (m->jnt_limited[id] != 0) hinge.lower = m->jnt_range[2 * id], hinge.upper = m->jnt_range[2 * id + 1];
    hinge.damping = m->dof_damping[m->jnt_dofadr[id]], hinge.stiffness = m->jnt_stiffness[id];
    for (int a = 0; a < m->nu; ++a) {
      if (m->actuator_trntype[a] != mjTRN_JOINT || m->actuator_trnid[2 * a] != id) continue;
      hinge.stiffness = -m->actuator_biasprm[mjNBIAS * a + 1], hinge.damping = -m->actuator_biasprm[mjNBIAS * a + 2];
      if (m->actuator_forcelimited[a] != 0) hinge.force = m->actuator_forcerange[2 * a + 1];
    }
    hinge.target = d->qpos[m->jnt_qposadr[id]];
    return joint(name, hinge, parent, path, rest);
  }

  std::string geom(const mjModel* m, int g, int count) {
    const mjtNum *size = m->geom_size + 3 * g, *p = m->geom_pos + 3 * g, *q = m->geom_quat + 4 * g;
    const std::string where = placed(pose_of(srf_engine::msgs::Transform{{p[0], p[1], p[2]}, {q[1], q[2], q[3], q[0]}}));
    const std::string bound = "rel material:binding:physics = " + at_root("looks/" + touch(m->geom_friction[3 * g], std::nullopt)) + "\n";
    std::string kind, inside, more;
    switch (m->geom_type[g]) {
      case mjGEOM_BOX: kind = "Cube"; break;
      case mjGEOM_SPHERE: kind = "Sphere", inside = "double radius = " + number(size[0]) + "\n"; break;
      case mjGEOM_CAPSULE: kind = "Capsule"; break;
      case mjGEOM_CYLINDER: kind = "Cylinder"; break;
      case mjGEOM_ELLIPSOID: kind = "Cylinder"; break;  // 닿는 면을 둥글린 바퀴
      case mjGEOM_MESH: kind = "Mesh", more = ", \"PhysicsMeshCollisionAPI\""; break;
      default: return {};
    }
    if (kind == "Cylinder" || kind == "Capsule") inside = "uniform token axis = \"Z\"\ndouble radius = " + number(size[0]) + "\ndouble height = " + number(2 * size[m->geom_type[g] == mjGEOM_ELLIPSOID ? 2 : 1]) + "\n";
    if (kind == "Mesh") {
      const int id = m->geom_dataid[g];
      std::string points, indices, counts;
      for (int v = 0; v < m->mesh_vertnum[id]; ++v) {
        const float* at = m->mesh_vert + 3 * (m->mesh_vertadr[id] + v);
        points += (v ? ", " : "") + tuple(at[0], at[1], at[2]);
      }
      for (int f = 0; f < m->mesh_facenum[id]; ++f) {
        const int* at = m->mesh_face + 3 * (m->mesh_faceadr[id] + f);
        counts += f ? ", 3" : "3", indices += (f ? ", " : "") + std::to_string(at[0]) + ", " + std::to_string(at[1]) + ", " + std::to_string(at[2]);
      }
      inside = "uniform token subdivisionScheme = \"none\"\nuniform token physics:approximation = \"convexHull\"\nint[] faceVertexCounts = [" + counts + "]\nint[] faceVertexIndices = [" + indices + "]\npoint3f[] points = [" + points + "]\n";
    }
    std::string order = where;
    if (kind == "Cube") {
      inside = "double size = 1\nfloat3 xformOp:scale = " + tuple(2 * size[0], 2 * size[1], 2 * size[2]) + "\n";
      order.replace(order.find("\"xformOp:orient\"]"), 17, "\"xformOp:orient\", \"xformOp:scale\"]");
    }
    return "def " + kind + " \"solid_" + std::to_string(count) + "\" (prepend apiSchemas = [\"PhysicsCollisionAPI\", \"MaterialBindingAPI\"" + more + "])\n{\nuniform token purpose = \"guide\"\n" + inside + bound + order + "}\n";
  }

  static std::string collider(const SolidPart& part, int count) {
    const Pose pose = Pose::translation(part.x, part.y, part.z0 + part.height / 2) * Pose::yaw(part.yaw) * Pose::axis_angle({0, 1, 0}, part.pitch);
    std::string kind = "Cube", inside = "double size = 1\n", order = placed(pose);
    if (part.shape == SolidShape::Box) {
      order = "double3 xformOp:translate = " + tuple(pose.t.x, pose.t.y, pose.t.z) + "\nquatf xformOp:orient = " + turn_text(pose) + "\nfloat3 xformOp:scale = " + tuple(2 * part.a, 2 * part.b, part.height) +
              "\nuniform token[] xformOpOrder = [\"xformOp:translate\", \"xformOp:orient\", \"xformOp:scale\"]\n";
    } else if (part.shape == SolidShape::Sphere) {
      kind = "Sphere", inside = "double radius = " + number(part.a) + "\n";
    } else {
      const bool round = part.shape == SolidShape::Capsule;  // USD 의 캡슐 길이는 양 끝의 반구를 빼고 잰다
      kind = round ? "Capsule" : "Cylinder", inside = "uniform token axis = \"Z\"\ndouble radius = " + number(part.a) + "\ndouble height = " + number(round ? std::max(0.0, part.height - 2 * part.a) : part.height) + "\n";
    }
    return "def " + kind + " \"solid_" + std::to_string(count) + "\" (prepend apiSchemas = [\"PhysicsCollisionAPI\"])\n{\nuniform token purpose = \"guide\"\n" + inside + order + "}\n";
  }

  struct Hinge {
    char kind;  // f 굳음 · r 돌기 · p 밀기
    Vec3 axis;
    std::optional<double> lower{}, upper{};
    double damping = 0.0, stiffness = 0.0, target = 0.0, force = 0.0;
  };
  // rest = 관절 0 일 때 부모에서 본 자식의 자리
  std::string joint(const std::string& name, const Hinge& hinge, const std::string& parent, const std::string& child, const Pose& rest) const {
    // USD 의 축은 x · y · z 뿐이다: x 가 우리 축이 되게 관절의 틀을 돌린다
    const double length = std::max(1e-9, std::hypot(hinge.axis.x, hinge.axis.y, hinge.axis.z));
    const Vec3 to{hinge.axis.x / length, hinge.axis.y / length, hinge.axis.z / length};
    const double side = std::hypot(to.y, to.z);
    const Pose axis = side > 1e-9 ? Pose::axis_angle({0.0, -to.z / side, to.y / side}, std::atan2(side, to.x)) : to.x > 0 ? Pose{} : Pose::yaw(std::acos(-1.0)), from = rest * axis;
    const bool moves = hinge.kind != 'f', driven = moves && (hinge.damping > 0.0 || hinge.stiffness > 0.0);
    const double unit = hinge.kind == 'r' ? kDegrees : 1.0;
    const std::string drive = hinge.kind == 'r' ? "angular" : "linear";
    std::string out = std::string("def ") + (hinge.kind == 'r' ? "PhysicsRevoluteJoint" : moves ? "PhysicsPrismaticJoint" : "PhysicsFixedJoint") + " \"" + name + "\"" + (driven ? " (prepend apiSchemas = [\"PhysicsDriveAPI:" + drive + "\"])" : "") +
                      "\n{\nrel physics:body0 = " + at_root(parent) + "\nrel physics:body1 = " + at_root(child) + "\npoint3f physics:localPos0 = " + tuple(from.t.x, from.t.y, from.t.z) + "\nquatf physics:localRot0 = " + turn_text(from) +
                      "\npoint3f physics:localPos1 = (0, 0, 0)\nquatf physics:localRot1 = " + turn_text(axis) + "\n";
    if (moves) out += "uniform token physics:axis = \"X\"\n";
    if (moves && hinge.lower && hinge.upper) out += "float physics:lowerLimit = " + number(*hinge.lower * unit) + "\nfloat physics:upperLimit = " + number(*hinge.upper * unit) + "\n";
    if (driven) {
      const std::string at = "float drive:" + drive + ":physics:";
      out += at + "damping = " + number(hinge.damping / unit) + "\n" + at + "stiffness = " + number(hinge.stiffness / unit) + "\n" + at + "targetPosition = " + number(hinge.target * unit) + "\n";
      if (hinge.force > 0.0) out += at + "maxForce = " + number(hinge.force) + "\n";
    }
    return out + "}\n";
  }

  std::string touch(const std::optional<double>& friction, const std::optional<double>& restitution) {
    std::string inside = "(prepend apiSchemas = [\"PhysicsMaterialAPI\"])\n{\n";
    if (friction) inside += "float physics:staticFriction = " + number(*friction) + "\nfloat physics:dynamicFriction = " + number(*friction) + "\n";
    if (restitution) inside += "float physics:restitution = " + number(*restitution) + "\n";
    return material(inside + "}\n", "touch");
  }

  std::string material(const std::string& inside, const char* name) {  // %s = 재질의 경로
    auto& known = looks_[inside];
    if (!known.empty()) return known;
    known = std::string(name) + "_" + std::to_string(looks_.size());
    std::string text = inside;
    const std::string path = "/" + root_ + "/looks/" + known;
    for (std::size_t i = 0; (i = text.find("%s", i)) != std::string::npos; i += path.size()) text.replace(i, 2, path);
    materials_ += "def Material \"" + known + "\" " + text;
    return known;
  }

  std::string look(const render::Material& m, const std::string& texture) {
    std::string surface, shaders;
    const auto sampler = [&](const char* name, const std::string& file, const char* space, const std::string& extra, const char* outputs) {
      shaders += std::string("def Shader \"") + name + "\"\n{\nuniform token info:id = \"UsdUVTexture\"\nasset inputs:file = @" + file + "@\nfloat2 inputs:st.connect = <%s/st.outputs:result>\n" +
                 "token inputs:wrapS = \"repeat\"\ntoken inputs:wrapT = \"repeat\"\ntoken inputs:sourceColorSpace = \"" + space + "\"\n" + extra + outputs + "}\n";
    };
    const auto beside = [&](const char* suffix) {
      const fs::path path(texture);
      return (path.parent_path() / (path.stem().string() + suffix + path.extension().string())).string();
    };
    if (m.texture) {
      const bool clear = m.see_through;
      const std::string paint = picture(texture, m.color, m.opacity);
      sampler("color", paint, "sRGB", "", clear ? "float3 outputs:rgb\nfloat outputs:a\n" : "float3 outputs:rgb\n");
      surface += "color3f inputs:diffuseColor.connect = <%s/color.outputs:rgb>\n";
      if (clear) surface += "float inputs:opacity.connect = <%s/color.outputs:a>\n";
      if (m.emissive > 0.0F) {
        sampler("glow", paint, "sRGB", m.emissive < 1.0F ? "float4 inputs:scale = " + tuple(m.emissive, m.emissive, m.emissive, 1.0) + "\n" : "", "float3 outputs:rgb\n");
        surface += "color3f inputs:emissiveColor.connect = <%s/glow.outputs:rgb>\n";
      }
    } else {
      surface += "color3f inputs:diffuseColor = " + color(m.color) + "\n";
      if (m.opacity < 1.0F) surface += "float inputs:opacity = " + number(m.opacity) + "\n";
      if (m.emissive > 0.0F) surface += "color3f inputs:emissiveColor = " + color(m.color, m.emissive) + "\n";
    }
    if (m.normal_map) {
      sampler("bumps", picture(beside("_normal")), "raw", "float4 inputs:scale = (2, 2, 2, 1)\nfloat4 inputs:bias = (-1, -1, -1, 0)\n", "float3 outputs:rgb\n");
      surface += "normal3f inputs:normal.connect = <%s/bumps.outputs:rgb>\n";
    }
    if (m.rough_map) {
      sampler("rough", picture(beside("_rough")), "raw", "", "float outputs:r\n");
      surface += "float inputs:roughness.connect = <%s/rough.outputs:r>\n";
    } else {
      surface += "float inputs:roughness = " + number(m.roughness.value_or(0.5F)) + "\n";
    }
    if (m.metallic_map) {
      sampler("metal", picture(beside("_metallic")), "raw", "", "float outputs:r\n");
      surface += "float inputs:metallic.connect = <%s/metal.outputs:r>\n";
    } else {
      surface += "float inputs:metallic = " + number(m.metallic) + "\n";
    }
    if (!shaders.empty()) shaders += "def Shader \"st\"\n{\nuniform token info:id = \"UsdPrimvarReader_float2\"\nstring inputs:varname = \"st\"\nfloat2 outputs:result\n}\n";
    return material("{\ntoken outputs:surface.connect = <%s/surface.outputs:surface>\ndef Shader \"surface\"\n{\nuniform token info:id = \"UsdPreviewSurface\"\n" + surface + "token outputs:surface\n}\n" + shaders + "}\n", "look");
  }

  // 곱하는 색 · 투명도는 그림에 입혀 쓴다: UsdUVTexture 의 scale 을 안 읽는 프로그램이 있다 (macOS 의 SceneKit)
  std::string picture(const std::string& file, const render::Color& tint = {1, 1, 1}, float opacity = 1.0F) {
    std::string& known = painted_[{file, tint, opacity}];
    if (!known.empty()) return known;
    std::vector<std::uint8_t> bytes = bytes_of(file);
    const fs::path path(file);
    std::string stem, kind = path.extension().string();
    if (tint != render::Color{1, 1, 1} || opacity < 1.0F) {
      QImage image = QImage::fromData(bytes.data(), static_cast<int>(bytes.size())).convertToFormat(QImage::Format_RGBA8888);
      if (image.isNull()) throw i18n::Error("srf-simulator.usd.no_picture", file.c_str());
      const std::array<float, 4> by{tint[0], tint[1], tint[2], opacity};
      bool clear = false;
      for (int y = 0; y < image.height(); ++y) {
        uchar* line = image.scanLine(y);
        for (int x = 0; x < image.width() * 4; ++x) line[x] = static_cast<uchar>(std::clamp(static_cast<float>(line[x]) * by[static_cast<std::size_t>(x % 4)] + 0.5F, 0.0F, 255.0F)), clear = clear || (x % 4 == 3 && line[x] < 255);
      }
      QByteArray made;
      QBuffer buffer(&made);
      kind = clear ? ".png" : ".jpg";
      if (!clear) image = image.convertToFormat(QImage::Format_RGB888);
      if (!image.save(&buffer, clear ? "PNG" : "JPG", clear ? -1 : 92)) throw i18n::Error("srf-simulator.world.cannot_write_the_image", file.c_str());
      bytes.assign(made.begin(), made.end());
    }
    for (const char c : path.stem().string()) stem += std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_' || c == '-' ? c : '_';
    known = "textures/" + stem + kind;
    for (int i = 2; pictures.contains(known); ++i) known = "textures/" + stem + "_" + std::to_string(i) + kind;
    pictures[known] = std::move(bytes);
    return known;
  }

  std::string shape(const render::Instance& instance) {
    const auto& scale = instance.material.uv_scale;
    const auto& move = instance.material.uv_offset;
    auto& known = meshes_[{instance.mesh, scale, move}];
    if (!known.empty()) return known;
    known = "shape_" + std::to_string(meshes_.size());
    const render::Mesh& mesh = *instance.mesh;
    std::string points, indices, normals, uvs, counts;
    std::map<std::array<float, 3>, std::size_t> corners;
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
      counts += "3, ";
      for (std::size_t k = 0; k < 3; ++k) {
        const auto& p = mesh.positions[i][k];
        const auto [found, fresh] = corners.try_emplace({p.x, p.y, p.z}, corners.size());
        if (fresh) points += tuple(p.x, p.y, p.z) + ", ";
        indices += std::to_string(found->second) + ", ";
        const auto& n = mesh.normals[i][k];
        normals += tuple(n.x, n.y, n.z) + ", ";
        if (mesh.uvs.size() != mesh.positions.size()) continue;  // STL 에는 그림 자리가 없다
        const auto& uv = mesh.uvs[i][k];
        uvs += tuple(uv.u * scale[0] + move[0], 1.0F - (uv.v * scale[1] + move[1])) + ", ";  // USD 의 그림 좌표는 아래가 0
      }
    }
    const auto list = [](std::string& text) { return "[" + text.substr(0, text.size() - 2) + "]"; };
    shapes_ += "def Mesh \"" + known + "\"\n{\nuniform token subdivisionScheme = \"none\"\nuniform bool doubleSided = 1\nint[] faceVertexCounts = " + list(counts) + "\nint[] faceVertexIndices = " + list(indices) +
               "\npoint3f[] points = " + list(points) + "\nnormal3f[] normals = " + list(normals) + " (interpolation = \"faceVarying\")\n" +
               (uvs.empty() ? "" : "texCoord2f[] primvars:st = " + list(uvs) + " (interpolation = \"faceVarying\")\n") + "}\n";
    return known;
  }

  std::set<std::string> names_{"looks", "shapes", "ground", "physics"};
  std::string root_, body_, materials_, shapes_;
  std::map<const Solid*, std::string> prims_;
  std::map<std::string, std::string> looks_;  // 글 → 이름
  std::map<std::tuple<std::string, render::Color, float>, std::string> painted_;
  std::map<std::tuple<std::shared_ptr<const render::Mesh>, std::array<float, 2>, std::array<float, 2>>, std::string> meshes_;
  std::set<std::string> left_out_;
};

}  // namespace

UsdExport export_usd(const WorldConfig& world, const std::string& file) {
  fs::path to = fs::absolute(file);
  if (!is_usd(file)) to += ".usdz";
  const std::string kind = to.extension().string();
  Writer writer(to.stem().string());
  writer.read(world);
  const std::string text = writer.text();
  if (kind != ".usdz" && !writer.pictures.empty() && to.parent_path().filename() != to.stem()) {
    const fs::path wanted = to.parent_path() / to.stem();
    fs::path folder = wanted;
    for (int i = 2; fs::exists(folder); ++i) folder = wanted.string() + "_" + std::to_string(i);
    to = folder / to.filename();
  }
  const auto failed = [&](const std::string& why) { return i18n::Error("srf-simulator.usd.cannot_write", to.c_str(), why.c_str()); };
  const auto save = [&](const fs::path& path, const std::vector<std::uint8_t>& bytes) {
    fs::create_directories(path.parent_path());
    const std::string part = path.string() + ".part";
    std::ofstream stream(part, std::ios::binary);
    stream.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    stream.close();
    if (!stream) throw failed(path.filename().string());
    fs::rename(part, path);
  };
  std::vector<std::uint8_t> out(text.begin(), text.end());
  if (kind != ".usda") {
    usd::Stage stage;
    std::string warn, error;
    if (!usd::LoadUSDFromMemory(out.data(), out.size(), &stage, &warn, &error)) throw failed(error);
    std::vector<std::uint8_t> crate;
    if (const auto done = usd::WriteUSDCToMemory(crate, stage); !done.success) throw failed(done.error);
    out = std::move(crate);
  }
  if (kind == ".usdz") {
    std::vector<std::uint8_t> zip;
    if (const auto done = usd::WriteUSDZFromUSDCAndAssetsToMemory(zip, out.data(), out.size(), writer.pictures); !done.success) throw failed(done.error);
    out = std::move(zip);
  } else {
    for (const auto& [name, bytes] : writer.pictures) save(to.parent_path() / name, bytes);
  }
  save(to, out);
  return {to.string(), std::move(writer.notes)};
}

}  // namespace srf_simulator
