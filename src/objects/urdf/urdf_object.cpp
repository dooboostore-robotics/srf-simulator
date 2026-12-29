#include "srf_engine/util/i18n/error.hpp"
#include "srf_simulator/objects/urdf/urdf_object.hpp"

#include <algorithm>
#include <memory>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <stdexcept>

#include "srf_engine/math.hpp"
#include "srf_simulator/mesh/mesh_io.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

namespace {
namespace math = srf_engine::math;

std::string text_of(const std::string& path) {
  std::ifstream stream(path);
  std::stringstream text;
  text << stream.rdbuf();
  return text.str();
}

std::string folder_of(const std::string& path) { return std::filesystem::path(path).parent_path().string(); }

mjsJoint* joint_of(mjsBody* body) {
  mjsJoint* last = nullptr;  // 눌리는 바퀴는 용수철 관절이 앞에 있다 (WheeledRobot::soften_wheels)
  for (mjsElement* e = body != nullptr ? mjs_firstChild(body, mjOBJ_JOINT, false) : nullptr; e != nullptr; e = mjs_nextChild(body, e, false)) last = mjs_asJoint(e);
  return last;
}

srf_engine::msgs::Transform transform_of(const Pose3D& p) { return {{p.x, p.y, p.z}, {p.q[1], p.q[2], p.q[3], p.q[0]}}; }
// MuJoCo 의 URDF 리더는 같은 파일을 다른 배율로 다시 쓰는 셋째 형상부터 처음 것을 가리킨다 (손가락 넷에 메시 하나, 둘은 뒤집어서: 두 번째 손의 한쪽이 안 뒤집혔다). 배율까지 같은 메시로 고쳐 가리킨다
void name_meshes(mjSpec* spec, const srf_engine::UrdfRobot& urdf) {
  for (const auto& link : urdf.links) {
    mjsBody* body = mjs_findBody(spec, link.name.c_str());
    mjsElement* e = body != nullptr ? mjs_firstChild(body, mjOBJ_GEOM, false) : nullptr;  // discardvisual: 충돌 형상만, 적힌 차례로
    for (const auto& collision : link.collisions) {
      if (e == nullptr) break;
      const mjsGeom* geom = mjs_asGeom(e);
      const auto& g = collision.geometry;
      for (mjsElement* m = mjs_firstElement(spec, mjOBJ_MESH); g.type == srf_engine::UrdfGeometryType::Mesh && m != nullptr; m = mjs_nextElement(spec, m)) {
        const mjsMesh* mesh = mjs_asMesh(m);
        if (std::equal(g.scale.begin(), g.scale.end(), mesh->scale) && std::filesystem::path(mjs_getString(mesh->file)).stem() == std::filesystem::path(g.filename).stem()) mjs_setString(geom->meshname, mjs_getString(mesh->name));
      }
      e = mjs_nextChild(body, e, false);
    }
  }
}
}  // namespace

mjSpec* read_urdf(const std::string& path, std::string& error, const std::map<std::string, std::string>& packages) {
  std::string urdf = robots::resolve_packages(text_of(path), folder_of(path), packages);
  if (const std::size_t robot = urdf.find("<robot"); robot != std::string::npos)
    urdf.insert(urdf.find('>', robot) + 1, "<mujoco><compiler strippath=\"false\" discardvisual=\"true\" fusestatic=\"false\" balanceinertia=\"true\"/></mujoco>");
  char why[1024] = "";
  mjSpec* spec = mj_parseXMLString(urdf.c_str(), nullptr, why, sizeof(why));
  if (spec == nullptr) error = why;
  else name_meshes(spec, srf_engine::parse_urdf(urdf));
  return spec;
}

std::map<std::string, std::string> joints_of_links(const std::string& urdf) {
  std::map<std::string, std::string> out;
  for (const auto& joint : srf_engine::parse_urdf(text_of(urdf)).joints) if (joint.movable()) out[joint.child] = joint.name;
  return out;
}

namespace {
mjsGeom* round_geom(const std::vector<std::pair<mjsGeom*, mjsGeom>>& geoms) {
  for (const auto& [geom, values] : geoms) if (values.type == mjGEOM_CYLINDER || values.type == mjGEOM_SPHERE) return geom;
  return nullptr;
}
}  // namespace

void UrdfLinks::attach(mjSpec* world, mjsBody* root, const std::string& prefix, bool degree) {
  links_.clear(), applied_.clear(), degree_ = degree, fresh_ = true;
  std::vector<mjsBody*> bodies{root};
  for (std::size_t i = 0; i < bodies.size(); ++i) {
    mjsBody* body = bodies[i];
    for (mjsElement* e = mjs_firstChild(body, mjOBJ_BODY, false); e != nullptr; e = mjs_nextChild(body, e, false)) bodies.push_back(mjs_asBody(e));
    Link link{};
    link.body = body, link.mass = body->mass;
    std::copy_n(body->pos, 3, link.pos.begin()), std::copy_n(body->quat, 4, link.quat.begin());
    std::copy_n(body->inertia, 3, link.inertia.begin()), std::copy_n(body->fullinertia, 6, link.fullinertia.begin());
    for (mjsElement* e = mjs_firstChild(body, mjOBJ_GEOM, false); e != nullptr; e = mjs_nextChild(body, e, false)) link.geoms.emplace_back(mjs_asGeom(e), *mjs_asGeom(e));
    if (mjsJoint* joint = joint_of(body); joint != nullptr && joint->type != mjJNT_FREE) {
      link.joint = joint, link.joint_values = *joint;
      const std::string name = mjs_getString(joint->name);
      for (mjsElement* e = mjs_firstElement(world, mjOBJ_ACTUATOR); e != nullptr; e = mjs_nextElement(world, e))
        if (name == mjs_getString(mjs_asActuator(e)->target)) link.motor = mjs_asActuator(e), link.motor_values = *link.motor;
    }
    links_.emplace(std::string(mjs_getString(body->name)).substr(prefix.size()), link);
  }
}

void UrdfLinks::check(const LinkConfigs& links) const {
  for (const auto& [name, value] : links) {
    const auto found = links_.find(name);
    if (found == links_.end()) throw i18n::Error("srf-simulator.urdf_object.the_urdf_has_no_such", name.c_str());
    const Link& link = found->second;
    if (value.mass && !(link.mass > 0.0)) throw i18n::Error("srf-simulator.urdf_object.mass_cannot_be_changed_the", name.c_str());
    if (value.friction && link.geoms.empty()) throw i18n::Error("srf-simulator.urdf_object.friction_cannot_be_changed_nothing", name.c_str());
    const mjsGeom* round = round_geom(link.geoms);
    if (value.radius && round == nullptr) throw i18n::Error("srf-simulator.urdf_object.radius_cannot_be_changed_what", name.c_str());
    if (value.shape && (round == nullptr || round->type == mjGEOM_SPHERE)) throw i18n::Error("srf-simulator.urdf_object.shape_cannot_become_ellipsoid_what", name.c_str());
    if ((value.joint_damping || value.joint_friction || value.joint_position) && link.joint == nullptr) throw i18n::Error("srf-simulator.urdf_object.the_link_has_no_moving", name.c_str());
    if ((value.motor_gain || value.motor_force) && link.motor == nullptr) throw i18n::Error("srf-simulator.urdf_object.the_link_has_no_motor", name.c_str());
  }
}

bool UrdfLinks::apply(Physics& physics, const LinkConfigs& links) {
  check(links);
  bool rebuild = false;
  for (auto& [name, link] : links_) {
    const auto at = [&, link_name = name](const LinkConfigs& from) { const auto found = from.find(link_name); return found == from.end() ? LinkConfig{} : found->second; };
    const LinkConfig now = at(links), before = at(applied_);
    if (now == before) continue;
    mjsBody* body = link.body;
    if (now.mass != before.mass) {
      const double by = now.mass.value_or(link.mass) / link.mass, old = body->mass;
      body->mass = link.mass * by;
      for (int i = 0; i < 3; ++i) body->inertia[i] = link.inertia[static_cast<std::size_t>(i)] * by;
      if (std::isfinite(link.fullinertia[0])) for (int i = 0; i < 6; ++i) body->fullinertia[i] = link.fullinertia[static_cast<std::size_t>(i)] * by;
      physics.scale_body_mass(mjs_getString(body->name), body->mass / old);
    }
    if (now.friction != before.friction)
      for (auto& [geom, values] : link.geoms) {
        geom->friction[0] = now.friction.value_or(values.friction[0]), geom->priority = now.friction ? 1 : values.priority;  // 상대의 마찰이 더 커도 이 값이 선다
        physics.push(geom);
      }
    if (link.joint != nullptr && (now.joint_damping != before.joint_damping || now.joint_friction != before.joint_friction)) {
      link.joint->damping = now.joint_damping.value_or(link.joint_values.damping), link.joint->frictionloss = now.joint_friction.value_or(link.joint_values.frictionloss);
      physics.push(link.joint);
    }
    if (link.motor != nullptr && (now.motor_gain != before.motor_gain || now.motor_force != before.motor_force)) {
      const mjsActuator& values = link.motor_values;
      const double by = now.motor_gain.value_or(values.gainprm[0]) / values.gainprm[0];  // 속도 항도 같은 비율 (같은 모터 · 전압)
      link.motor->gainprm[0] = values.gainprm[0] * by, link.motor->biasprm[1] = values.biasprm[1] * by, link.motor->biasprm[2] = values.biasprm[2] * by;
      link.motor->forcerange[0] = now.motor_force ? -*now.motor_force : values.forcerange[0], link.motor->forcerange[1] = now.motor_force.value_or(values.forcerange[1]);
      physics.push(link.motor);
    }
    if (now.joint_position != before.joint_position) {
      const double q = now.joint_position.value_or(0.0);
      if (const int id = fresh_ ? -1 : physics.joint(mjs_getString(link.joint->name)); id >= 0) {
        physics.data()->qpos[physics.model()->jnt_qposadr[id]] = q, physics.data()->qvel[physics.model()->jnt_dofadr[id]] = 0.0;
      } else {  // 처음부터 그만큼 간 자리에 만든다 (ref = 이 자리의 관절 값)
        link.position = q;
        link.joint->ref = q * (link.joint->type == mjJNT_HINGE && degree_ ? 180.0 / 3.14159265358979323846 : 1.0);
      }
    }
    const bool moved = now.x != before.x || now.y != before.y || now.z != before.z || now.radius != before.radius || now.shape != before.shape;
    if (!moved && link.position == 0.0) continue;
    if (mjsGeom* round = round_geom(link.geoms)) {
      const mjsGeom& values = std::find_if(link.geoms.begin(), link.geoms.end(), [&](const auto& entry) { return entry.first == round; })->second;
      const double radius = now.radius.value_or(values.size[0]);
      round->type = now.shape ? mjGEOM_ELLIPSOID : values.type;
      round->size[0] = radius, round->size[1] = now.shape ? radius : values.size[1], round->size[2] = now.shape ? values.size[1] : values.size[2];
      body->pos[2] = now.z.value_or(link.pos[2] + radius - values.size[0]);  // 밑면이 그 높이에: 안 그러면 바퀴와 뒤 볼의 무게 나눔이 바뀐다
    } else {
      body->pos[2] = now.z.value_or(link.pos[2]);
    }
    body->pos[0] = now.x.value_or(link.pos[0]), body->pos[1] = now.y.value_or(link.pos[1]);
    if (link.position != 0.0) {
      const srf_engine::msgs::Quaternion turned{link.quat[1], link.quat[2], link.quat[3], link.quat[0]};
      const srf_engine::msgs::Vector3 axis{link.joint->axis[0], link.joint->axis[1], link.joint->axis[2]};
      if (link.joint->type == mjJNT_SLIDE) {
        const auto along = math::rotate(turned, axis);
        body->pos[0] += along.x * link.position, body->pos[1] += along.y * link.position, body->pos[2] += along.z * link.position;
      } else {
        const auto q = math::multiply(turned, math::from_axis_angle(axis, link.position));
        body->quat[0] = q.w, body->quat[1] = q.x, body->quat[2] = q.y, body->quat[3] = q.z;
      }
    }
    rebuild = rebuild || moved;
  }
  applied_ = links, fresh_ = false;
  if (rebuild) physics.changed();
  return rebuild;
}

namespace {
void check_no_motors(const ObjectConfig& config) {
  for (const auto& [link, value] : config.links)
    if (value.motor_gain || value.motor_force || value.encoder_offset) throw i18n::Error("srf-simulator.urdf_object.motors_and_encoders_are_only", (config.name + "/" + link).c_str());
}
}  // namespace

UrdfObject::UrdfObject(const ObjectConfig& config) : config_(config), urdf_(srf_engine::parse_urdf(text_of(config.urdf))) {
  name = config.name;
  is_static = config.body_type == BodyType::Static;
  sides = 0;  // 화면은 visuals() 로 그린다
  check_no_motors(config);
  for (const auto& link : urdf_.links)
    for (const auto& visual : link.visuals) {
      Part part{link.name, {}};
      RobotVisual& v = part.visual;
      const auto& g = visual.geometry;
      switch (g.type) {
        case srf_engine::UrdfGeometryType::Box: v.type = RobotVisualType::Box, v.size = g.size; break;
        case srf_engine::UrdfGeometryType::Cylinder: v.type = RobotVisualType::Cylinder, v.radius = g.radius, v.length = g.length; break;
        case srf_engine::UrdfGeometryType::Sphere: v.type = RobotVisualType::Sphere, v.radius = g.radius; break;
        case srf_engine::UrdfGeometryType::Mesh:
          if (g.scale[0] != g.scale[1] || g.scale[0] != g.scale[2]) throw i18n::Error("srf-simulator.urdf_object.a_mesh_scale_that_differs", (name + "/" + link.name).c_str());
          v.type = RobotVisualType::Mesh, v.mesh = load_mesh(robots::resolve_package_path(folder_of(config.urdf), g.filename, config.packages), g.scale[0]);
          break;
        case srf_engine::UrdfGeometryType::None: continue;
      }
      if (const auto color = urdf_.materials.find(visual.material); color != urdf_.materials.end()) v.color = {color->second[0], color->second[1], color->second[2]}, v.opacity = color->second[3];
      v.transform = {{visual.xyz[0], visual.xyz[1], visual.xyz[2]}, math::from_rpy(visual.rpy[0], visual.rpy[1], visual.rpy[2])};
      parts_.push_back(std::move(part));
    }
  place(config.pose);
}

std::string UrdfObject::kind() const { return config_.files.empty() ? config_.name : config_.files.back(); }

void UrdfObject::place(const ObjectPose& at) {
  pose = {at.x, at.y, at.yaw}, z = at.z;
  const auto q = math::from_rpy(at.roll, at.pitch, at.yaw);
  orientation = {q.w, q.x, q.y, q.z};
}

void UrdfObject::tick(double, double) {
  if (root_ != nullptr || world == nullptr || world->physics() == nullptr) return;
  Physics& physics = *world->physics();
  std::string error;
  const std::unique_ptr<mjSpec, void (*)(mjSpec*)> source(read_urdf(config_.urdf, error, config_.packages), [](mjSpec* s) { mj_deleteSpec(s); });  // 붙인 몸은 월드의 spec 이 같이 쥔다
  mjSpec* spec = source.get();
  if (spec == nullptr) throw i18n::Error("srf-simulator.urdf_object.mujoco_cannot_read_the_urdf", name.c_str(), error.c_str());
  mjsBody* root = mjs_findBody(spec, urdf_.root.c_str());
  if (root == nullptr) throw i18n::Error("srf-simulator.urdf_object.the_root_link_of_the", name.c_str(), urdf_.root.c_str());
  if (!is_static) mjs_setString(mjs_addFreeJoint(root)->name, "free");
  for (mjsElement* e = mjs_firstElement(spec, mjOBJ_GEOM); e != nullptr; e = mjs_nextElement(spec, e)) {
    mjsGeom* g = mjs_asGeom(e);
    g->contype = kEnvironmentContype, g->conaffinity = kEnvironmentConaffinity, g->group = kEnvironmentGroup;
    g->friction[0] = 0.6;
  }
  const std::string prefix = name + "/";
  mjsFrame* frame = mjs_addFrame(physics.world_body(), nullptr);
  frame->pos[0] = pose.x, frame->pos[1] = pose.y, frame->pos[2] = z;
  for (int i = 0; i < 4; ++i) frame->quat[i] = orientation[static_cast<std::size_t>(i)];
  root_ = mjs_attachBody(frame, root, prefix.c_str(), "");
  if (root_ == nullptr) throw i18n::Error("srf-simulator.urdf_object.cannot_attach_to_mujoco", name.c_str(), mjs_getError(physics.spec()));
  body = prefix + urdf_.root;
  links_.attach(physics.spec(), root_, prefix, spec->compiler.degree != 0);
  links_.apply(physics, config_.links);
  // 뿌리에 fixed 로 이어진 link 들은 한 몸이고, 그 몸에 관절로 붙은 것과는 안 부딪힌다. 뿌리가 세상에 고정되면 MuJoCo 가 스스로 빼지 않는다
  if (is_static) {
    std::vector<std::string> one{urdf_.root}, moving;
    for (std::size_t i = 0; i < one.size(); ++i)
      for (const auto& joint : urdf_.joints) if (joint.parent == one[i]) (joint.movable() ? moving : one).push_back(joint.child);
    for (std::size_t i = 0; i < moving.size(); ++i)  // 움직이는 쪽도 fixed 로 이어진 것까지
      for (const auto& joint : urdf_.joints) if (joint.parent == moving[i] && !joint.movable()) moving.push_back(joint.child);
    for (const auto& a : one)
      for (const auto& b : moving) {
        mjsExclude* pair = mjs_addExclude(physics.spec());
        mjs_setString(pair->bodyname1, (prefix + a).c_str()), mjs_setString(pair->bodyname2, (prefix + b).c_str());
      }
  }
  physics.changed();
}

void UrdfObject::sync(const Physics& physics) {
  WorldObject::sync(physics);
  for (const auto& link : urdf_.links)
    if (const int id = physics.body(name + "/" + link.name); id >= 0) poses_[link.name] = transform_of(physics.body_pose(id));
}

void UrdfObject::detach(Physics& physics) {
  if (root_ == nullptr) return;
  mjs_detachBody(physics.spec(), root_);
  root_ = nullptr;
  body.clear();
  physics.changed();
}

void UrdfObject::visuals(std::vector<RobotVisual>& out) const {
  for (const auto& part : parts_) {
    const auto at = poses_.find(part.link);
    if (at == poses_.end()) continue;
    out.push_back(part.visual);
    out.back().transform = math::compose(at->second, part.visual.transform);
  }
}

bool UrdfObject::apply(const ObjectConfig& next) {
  if (next.pose == config_.pose && next.links == config_.links && next.urdf == config_.urdf && next.body_type == config_.body_type) return false;
  if (root_ != nullptr && next.pose == config_.pose && next.urdf == config_.urdf && next.body_type == config_.body_type) {  // link 값만
    check_no_motors(next);
    const bool rebuild = links_.apply(*world->physics(), next.links);
    config_ = next;
    return rebuild;
  }
  UrdfObject fresh(next);  // 잘못된 값이면 지금 것을 떼기 전에 멈춘다
  if (world != nullptr && world->physics() != nullptr) detach(*world->physics());
  const bool moved = !(next.pose == config_.pose) || is_static;
  config_ = next, urdf_ = std::move(fresh.urdf_), parts_ = std::move(fresh.parts_), is_static = fresh.is_static;
  if (moved) place(next.pose);
  return true;
}

ObjectConfig UrdfObject::config() const {
  ObjectConfig out = config_;
  if (root_ == nullptr || world->physics()->model() == nullptr) return out;
  const auto round = [](double value) { return std::round(value * 1e6) / 1e6 + 0.0; };
  if (!is_static) {
    const auto rpy = math::to_rpy({orientation[1], orientation[2], orientation[3], orientation[0]});
    const auto want = math::from_rpy(out.pose.roll, out.pose.pitch, out.pose.yaw);
    const double dot = want.w * orientation[0] + want.x * orientation[1] + want.y * orientation[2] + want.z * orientation[3];
    if (std::hypot(pose.x - out.pose.x, pose.y - out.pose.y, z - out.pose.z) > 1e-3 || 2.0 * std::acos(std::min(1.0, std::abs(dot))) > 1e-3)
      out.pose = {round(pose.x), round(pose.y), round(z), round(rpy.roll), round(rpy.pitch), round(rpy.yaw)};
  }
  for (const auto& joint : urdf_.joints) {
    const int id = joint.movable() ? world->physics()->joint(name + "/" + joint.name) : -1;
    if (id < 0) continue;
    double q = world->physics()->data()->qpos[world->physics()->model()->jnt_qposadr[id]];
    if (joint.type != "continuous" && joint.has_limits) q = std::clamp(q, joint.lower, joint.upper);
    const auto link = out.links.find(joint.child);
    if (std::abs(q - (link != out.links.end() ? link->second.joint_position.value_or(0.0) : 0.0)) > 1e-3) out.links[joint.child].joint_position = round(q);
  }
  return out;
}

}  // namespace srf_simulator
