#include "srf_engine/util/i18n/error.hpp"
#include "srf_simulator/objects/solid/solid.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <stdexcept>

#include "srf_engine/math.hpp"
#include "srf_simulator/physics.hpp"

namespace srf_simulator {

namespace i18n = srf_engine::i18n;


namespace {
constexpr double kPi = 3.14159265358979323846;

double volume(const SolidPart& p) {
  const double ball = 4.0 / 3.0 * kPi * p.a * p.a * p.a;
  switch (p.shape) {
    case SolidShape::Box: return 8.0 * p.a * p.b * (p.height / 2.0);
    case SolidShape::Cylinder: return kPi * p.a * p.a * p.height;
    case SolidShape::Sphere: return ball;
    case SolidShape::Capsule: return kPi * p.a * p.a * std::max(0.0, p.height - 2.0 * p.a) + ball;
    case SolidShape::Mesh: return 0.0;
  }
  return 0.0;
}

// 부품 방향: 오브젝트 기준 yaw 다음 pitch (w, x, y, z)
std::array<double, 4> part_quat(double yaw, double pitch) {
  const double cy = std::cos(yaw / 2.0), sy = std::sin(yaw / 2.0), cp = std::cos(pitch / 2.0), sp = std::sin(pitch / 2.0);
  return {cy * cp, -sy * sp, cy * sp, sy * cp};  // q_yaw(z) * q_pitch(y)
}
}  // namespace

SolidPart hidden_rod(const Vec3f& from, const Vec3f& to, double radius, Color color, double yaw) {
  const double x = to[0] - from[0], y = to[1] - from[1], z = to[2] - from[2], length = std::sqrt(x * x + y * y + z * z);
  const double mx = (from[0] + to[0]) / 2.0, my = (from[1] + to[1]) / 2.0, mz = (from[2] + to[2]) / 2.0, c = std::cos(yaw), s = std::sin(yaw);
  SolidPart part = hidden(capsule(mx * c - my * s, mx * s + my * c, radius, mz - length / 2.0, length, color));
  part.yaw = yaw + std::atan2(y, x), part.pitch = std::acos(z / length);
  return part;
}

Solid::Solid(std::vector<SolidPart> parts, double solid_mass) : parts_(std::move(parts)) {
  mass = solid_mass;
  is_static = solid_mass <= 0.0;
  sides = 0;  // 화면은 visuals() 로 그린다 (원기둥 · 다각기둥 경로를 쓰지 않는다)
  for (const auto& part : parts_) height = std::max(height, part.z0 + part.height);
  if (!parts_.empty()) color = parts_.front().color;
}

Solid::Solid(SolidShape shape, double a, double b, double solid_height, double solid_mass, std::array<double, 3> solid_color)
    : Solid({SolidPart{shape, 0.0, 0.0, a, b, 0.0, solid_height, 0.0, solid_color, true, false}}, solid_mass) {}

namespace {
std::array<double, 4> quat_of(const ObjectPose& at) {
  const auto q = srf_engine::math::from_rpy(at.roll, at.pitch, at.yaw);
  return {q.w, q.x, q.y, q.z};
}

bool same_shape(const SolidPart& a, const SolidPart& b) {
  const Surface &s = a.surface, &t = b.surface;
  const bool mesh = a.mesh_file.empty() && b.mesh_file.empty() ? a.mesh == b.mesh : a.mesh_file == b.mesh_file && a.scale == b.scale;
  return mesh && a.shape == b.shape && a.x == b.x && a.y == b.y && a.a == b.a && a.b == b.b && a.z0 == b.z0 && a.height == b.height && a.yaw == b.yaw && a.pitch == b.pitch &&
         a.color == b.color && a.collides == b.collides && a.overhead == b.overhead && a.emission == b.emission && a.visible == b.visible && a.sensed == b.sensed &&
         a.scan_mesh == b.scan_mesh && s.texture == t.texture && s.size == t.size && s.gloss == t.gloss && s.opacity == t.opacity && s.contrast == t.contrast &&
         s.roughness == t.roughness && s.metallic == t.metallic;
}
}  // namespace

srf_engine::msgs::Transform transform_of(const ObjectPose& at) { return {{at.x, at.y, at.z}, srf_engine::math::from_rpy(at.roll, at.pitch, at.yaw)}; }

ObjectPose pose_of(const srf_engine::msgs::Transform& t) {
  const auto rpy = srf_engine::math::to_rpy(t.rotation);
  return {t.translation.x, t.translation.y, t.translation.z, rpy.roll, rpy.pitch, rpy.yaw};
}

// 관절이 position 만큼 간 자리
srf_engine::msgs::Transform motion(const JointConfig& joint) {
  const srf_engine::msgs::Vector3 axis{joint.axis[0], joint.axis[1], joint.axis[2]};
  const double length = std::hypot(axis.x, axis.y, axis.z), q = joint.position;
  if (joint.type == JointType::Prismatic) return {{axis.x / length * q, axis.y / length * q, axis.z / length * q}, {0, 0, 0, 1}};
  if (joint.type == JointType::Fixed) return {};
  return {{0, 0, 0}, srf_engine::math::from_axis_angle({axis.x / length, axis.y / length, axis.z / length}, q)};
}

bool near(const srf_engine::msgs::Transform& a, const srf_engine::msgs::Transform& b) {  // 1 mm · 0.001 rad
  const auto &p = a.translation, &q = b.translation;
  const double dot = a.rotation.x * b.rotation.x + a.rotation.y * b.rotation.y + a.rotation.z * b.rotation.z + a.rotation.w * b.rotation.w;
  return std::hypot(p.x - q.x, p.y - q.y, p.z - q.z) < 1e-3 && 2.0 * std::acos(std::min(1.0, std::abs(dot))) < 1e-3;
}

Solid::Solid(const ObjectConfig& config, Solid* parent) {
  if (config.seed && config.seed->number) seed = *config.seed->number;
  adopt(config, parent);
}

void Solid::adopt(const ObjectConfig& config, Solid* parent) {
  parent_ = parent, config_ = config;
  if (std::none_of(config_->one_of.begin(), config_->one_of.end(), [](const auto& shape) { return shape.own_objects; })) config_->objects.clear();  // 안의 물건은 저마다 안다. 모양마다 다르면 다른 모양의 것을 잃지 않게 둔다
  name = parent != nullptr ? parent->name + "/" + config.name : config.name;
  if (parent != nullptr) parent->children_.push_back(this);
  set_shape(config);
  object_physics_ = config.physics;
  place(parent != nullptr ? pose_of(target()) : config.pose);
}

Solid* Solid::anchor() {
  Solid* root = this;
  while (root->fastened()) root = root->parent_;
  return root;
}

bool Solid::bears() const {
  return std::any_of(children_.begin(), children_.end(), [](const Solid* child) { return child->jointed() || (child->fastened() && child->bears()); });
}

void Solid::leave_parent() {
  if (parent_ != nullptr) std::erase(parent_->children_, this);
  parent_ = nullptr;
}

srf_engine::msgs::Transform Solid::frame() const {
  if (is_static) return {{pose.x, pose.y, base_z_}, srf_engine::math::from_yaw(pose.theta)};
  return {{pose.x, pose.y, z}, {orientation[1], orientation[2], orientation[3], orientation[0]}};
}

srf_engine::msgs::Transform Solid::target() const {
  auto at = transform_of(config_->pose);
  if (parent_ != nullptr) at = srf_engine::math::compose(parent_->frame(), at);
  return config_->joint ? srf_engine::math::compose(at, motion(*config_->joint)) : at;
}

void Solid::follow(const srf_engine::msgs::Transform& before) {
  using namespace srf_engine::math;
  if (jointed()) {
    if (!parent_->is_static) return;  // 부모 몸을 따라간다
    if (attached_) detach(*world->physics());  // 세상에 박힌 관절의 자리는 모델을 다시 만들어야 바뀐다
    place(pose_of(target()));
    return;
  }
  const auto inside = compose(inverse(before), frame());
  if (is_static || near(inside, transform_of(config_->pose))) place(pose_of(compose(parent_->frame(), inside)));  // 도는 중 밀려난 것은 두고 간다
}

void Solid::set_joint(const JointConfig& next) {
  if (joint_ == nullptr) return;
  Physics& physics = *world->physics();
  joint_->damping = next.damping, joint_->frictionloss = next.friction, joint_->stiffness = next.stiffness;
  const int id = physics.joint(name + "/joint");
  if (id < 0) return;
  mjModel* model = const_cast<mjModel*>(physics.model());
  model->dof_damping[model->jnt_dofadr[id]] = next.damping, model->dof_frictionloss[model->jnt_dofadr[id]] = next.friction, model->jnt_stiffness[id] = next.stiffness;
  if (next.position != config_->joint->position) physics.data()->qpos[model->jnt_qposadr[id]] = model->qpos_spring[model->jnt_qposadr[id]] = next.position;
}

void Solid::set_shape(const ObjectConfig& config) {
  parts_.clear();
  height = 0.0, sides = 0;
  const ObjectConfig& shape = config.shape(seed);
  for (const auto& [part_name, part] : shape.parts) parts_.push_back(part), height = std::max(height, part.z0 + part.height);
  if (!parts_.empty()) color = parts_.front().color;
  lights_ = shape.lights, contact_shadow_ = shape.contact_shadow;
  turns_.clear();
  is_static = config.body_type == BodyType::Static;
  mass = is_static ? 0.0 : *config.physics.mass;
  code_mass_ = mass;
  shell_.reset(), limp_.reset(), bent_.clear();  // 아래에서 던져도 옛 모양의 것이 남지 않는다
  if (config.soft) {
    if (!config.soft->stiffness || !config.soft->core || !config.soft->yield) throw i18n::Error("srf-simulator.solid.soft_write_stiffness_core_and", config.name.c_str());
    shell_ = std::make_unique<SoftShell>(*config.soft, parts_);
  }
  if (config.limp) limp_ = std::make_unique<LimpBody>(*config.limp, parts_);
  graspable = !is_static;  // 집히는지는 크기와 물리가 정한다
  if (!is_static && std::none_of(parts_.begin(), parts_.end(), [](const SolidPart& part) { return part.collides; })) throw i18n::Error("srf-simulator.solid.dynamic_needs_at_least_one", name.c_str());
}

void Solid::place(const ObjectPose& at) {
  const auto before = frame();
  pose = {at.x, at.y, at.yaw};
  z = is_static ? 0.0 : at.z, base_z_ = is_static ? at.z : 0.0;
  orientation = quat_of(at);
  velocity = {0.0, 0.0};
  on_path_.reset();
  Physics* physics = attached_ ? world->physics() : nullptr;
  if (physics != nullptr && is_static) {
    for (const auto& [geom, index] : static_geoms_) {
      const auto [pos, quat] = static_pose(parts_[index]);
      physics->set_geom_pose(geom, pos, quat);
    }
  } else if (physics != nullptr && physics->body(body) >= 0) {
    Pose3D placed;
    placed.x = at.x, placed.y = at.y, placed.z = at.z == 0.0 && at.roll == 0.0 && at.pitch == 0.0 ? 0.002 : at.z, placed.q = orientation;
    physics->place(body, placed);
  }
  for (Solid* child : children_) child->follow(before);
}

void Solid::put(const ObjectPose& at) { place(parent_ != nullptr ? pose_of(srf_engine::math::compose(parent_->frame(), transform_of(at))) : at); }

void Solid::detach(Physics& physics) {
  if (!attached_) return;
  for (Solid* child : children_) if (child->jointed() || child->fastened()) child->detach(physics);  // 내 몸을 지우면 그 아래의 몸도 지워진다: 다음 tick 에 다시 붙는다
  if (shell_) shell_->detach();
  if (limp_) limp_->detach();
  if (holder_ != nullptr) mjs_detachBody(physics.spec(), holder_);
  else for (auto* geom : all_geoms_) mjs_delete(geom->element);
  attached_ = false, surface_set_ = false, holder_ = nullptr, joint_ = nullptr;
  body.clear(), geoms_.clear(), all_geoms_.clear(), static_geoms_.clear();
  physics.changed();
}

bool Solid::apply(const ObjectConfig& next) {
  check(next.physics, next.name);
  if (next.body_type == BodyType::Dynamic && !next.physics.mass) throw i18n::Error("srf-simulator.solid.dynamic_needs_mass", next.name.c_str());
  const ObjectConfig before = config_ ? *config_ : config();
  const auto fixed_part = [](std::optional<JointConfig> joint) {  // 도는 모델에 바로 쓸 수 있는 칸은 뺀다
    if (joint) joint->damping = joint->friction = joint->position = joint->stiffness = 0.0, joint->walk.reset();
    return joint;
  };
  const bool moved = !(next.pose == before.pose);
  if (moved) on_path_.reset();
  if (next.shape(seed).animation != before.shape(seed).animation) animated_since_.reset(), animated_.reset(), round_ = 0.0;
  if (next.path != before.path) on_path_.reset(), next_point_ = 0, waited_ = 0.0, arrived_ = false;
  const ObjectConfig &shape = next.shape(seed), &now_shape = before.shape(seed);
  const bool frozen = next.joint && before.joint && joint_ == nullptr && next.joint->position != before.joint->position;  // 굳힌 관절의 자리는 모양이다
  const bool reshaped = frozen || next.articulated != before.articulated || fixed_part(next.joint) != fixed_part(before.joint) || (moved && jointed()) || next.body_type != before.body_type || next.soft != before.soft || next.limp != before.limp || !std::equal(shape.parts.begin(), shape.parts.end(), now_shape.parts.begin(), now_shape.parts.end(),
                                                                          [](const auto& a, const auto& b) { return same_shape(a.second, b.second); });
  if (!reshaped && next.joint && jointed()) set_joint(*next.joint);
  config_ = next;
  if (std::none_of(config_->one_of.begin(), config_->one_of.end(), [](const auto& shape) { return shape.own_objects; })) config_->objects.clear();  // 안의 물건은 저마다 안다. 모양마다 다르면 다른 모양의 것을 잃지 않게 둔다
  if (!reshaped) {
    lights_ = shape.lights, contact_shadow_ = shape.contact_shadow;
    set_object_physics(next.physics);
    if (moved) place(parent_ != nullptr ? pose_of(target()) : next.pose);
    return false;
  }
  const ObjectPose now = parent_ != nullptr && (moved || next.joint) ? pose_of(target()) : moved ? next.pose : ObjectPose{pose.x, pose.y, before.body_type == BodyType::Static ? base_z_ : z, 0.0, 0.0, pose.theta};
  if (attached_) detach(*world->physics());
  set_shape(next);
  object_physics_ = next.physics;
  place(now);  // 다음 tick 에 새 모양으로 붙는다
  return true;
}

ObjectConfig Solid::config() const {
  ObjectConfig out;
  if (config_) {
    out = *config_;
  } else {
    out.name = name.empty() ? kind() : name;
    out.body_type = is_static ? BodyType::Static : BodyType::Dynamic;
    if (!is_static) out.physics.mass = mass;
    for (const auto& part : parts_) {
      const bool alone = parts_.size() == 1 && part.x == 0.0 && part.y == 0.0 && part.z0 == 0.0 && part.yaw == 0.0 && part.pitch == 0.0;
      out.parts.emplace_back(alone ? "" : "part_" + std::to_string(out.parts.size() + 1), part);
    }
    out.lights = lights_, out.contact_shadow = contact_shadow_;
  }
  out.physics = merged(out.physics, object_physics_);
  if (jointed()) {  // 자리는 부모에 박혀 있고, 간 만큼만 바뀐다
    const int id = joint_ != nullptr ? world->physics()->joint(name + "/joint") : -1;
    if (id < 0 || out.joint->stiffness > 0.0 || out.joint->walk || out.shape(seed).animation) return out;  // 용수철이나 정해진 움직임이 돌려놓는다
    double q = world->physics()->data()->qpos[world->physics()->model()->jnt_qposadr[id]];
    if (out.joint->lower) q = std::clamp(q, *out.joint->lower, *out.joint->upper);  // 끝은 무르다: 밀면 조금 넘어간다
    if (std::abs(q - out.joint->position) > 1e-3) out.joint->position = std::round(q * 1e6) / 1e6 + 0.0;
    return out;
  }
  if (parent_ != nullptr) {
    const auto inside = srf_engine::math::compose(srf_engine::math::inverse(parent_->frame()), frame());
    if (near(inside, transform_of(out.pose))) return out;
    const auto round = [](double value) { return std::round(value * 1e6) / 1e6 + 0.0; };
    const auto at = pose_of(inside);
    out.pose = {round(at.x), round(at.y), round(at.z), round(at.roll), round(at.pitch), round(at.yaw)};
    return out;
  }
  if (out.shape(seed).animation) return out;  // 놓인 자리에서 정해진 대로 움직이는 중이다
  ObjectPose now{pose.x, pose.y, is_static ? base_z_ : z, 0.0, 0.0, pose.theta};
  if (!is_static) {
    const auto rpy = srf_engine::math::to_rpy({orientation[1], orientation[2], orientation[3], orientation[0]});
    now.roll = rpy.roll, now.pitch = rpy.pitch, now.yaw = rpy.yaw;
  }
  const auto apart = [](const std::array<double, 4>& a, const std::array<double, 4>& b) { return 2.0 * std::acos(std::min(1.0, std::abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]))); };
  const bool stayed = config_ && std::hypot(now.x - out.pose.x, now.y - out.pose.y, now.z - out.pose.z) < 1e-3 && apart(quat_of(now), quat_of(out.pose)) < 1e-3;
  if (!stayed) {
    const auto round = [](double value) { return std::round(value * 1e6) / 1e6 + 0.0; };
    out.pose = {round(now.x), round(now.y), round(now.z), round(now.roll), round(now.pitch), round(now.yaw)};
    if (std::abs(now.z) < 1e-3 && std::abs(now.roll) < 1e-3 && std::abs(now.pitch) < 1e-3) out.pose.z = out.pose.roll = out.pose.pitch = 0.0;  // 바닥에 앉아 있다
  }
  return out;
}

std::string Solid::kind() const { return !config_ ? "object" : config_->files.empty() ? config_->name : config_->files.back(); }

// 고정 물체 부품의 월드 자리 · 방향 (지금 pose 기준)
std::pair<std::array<double, 3>, std::array<double, 4>> Solid::static_pose(const SolidPart& part) const {
  const double wx = pose.x + std::cos(pose.theta) * part.x - std::sin(pose.theta) * part.y;
  const double wy = pose.y + std::sin(pose.theta) * part.x + std::cos(pose.theta) * part.y;
  return {{wx, wy, base_z_ + part.z0 + part.height / 2.0}, part_quat(pose.theta + part.yaw, part.pitch)};
}

void Solid::move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) {
  if (jointed()) return;  // 관절에 붙은 것은 부모를 옮긴다
  if (is_static && !children_.empty()) return place({new_pose.x, new_pose.y, base_z_, 0.0, 0.0, new_pose.theta});
  const auto carried = frame();
  pose = new_pose;
  z = is_static ? 0.0 : std::max(0.0, new_z);
  velocity = {0.0, 0.0};
  on_path_.reset();  // 옮겨 놓은 자리에서 길을 이어 간다
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (!attached_ || physics == nullptr) return;
  if (!is_static) {
    const int id = physics->body(body);
    const Pose3D before = physics->body_pose(id);
    Pose3D placed;
    placed.x = pose.x, placed.y = pose.y, placed.z = z + 0.002;
    placed.q = {std::cos(pose.theta / 2.0), 0.0, 0.0, std::sin(pose.theta / 2.0)};
    physics->place(body, placed);
    // 새 자리가 다른 물체와 5 mm 넘게 겹치면 가지 않는다 (직전 자리에 남는다): 겹친 채 놓으면 물리가 한 번에 밀어내 물체가 튀어 오른다.
    //   사람이 끌다가 다른 물건에 막히는 것과 같다
    const mjModel* m = physics->model();
    const mjData* d = physics->data();
    for (int i = 0; i < d->ncon; ++i) {
      const auto& c = d->contact[i];
      if (c.geom[0] < 0 || c.geom[1] < 0) continue;  // 껍질 (flex) 접촉에는 형상이 없다
      const bool mine = m->geom_bodyid[c.geom[0]] == id || m->geom_bodyid[c.geom[1]] == id;
      if (mine && c.dist < -0.005) {
        physics->place(body, before);
        pose = {before.x, before.y, before.yaw()};
        z = before.z;
        orientation = before.q;
        return;
      }
    }
    orientation = placed.q;
    for (Solid* child : children_) child->follow(carried);
    return;
  }
  for (const auto& [name, index] : static_geoms_) {
    const auto [pos, quat] = static_pose(parts_[index]);
    physics->set_geom_pose(name, pos, quat);
  }
}

void Solid::set_object_physics(const ObjectPhysics& object) {
  check(object, kind());
  if (is_static && (object.mass || object.grip_friction || object.grip_stiffness)) throw i18n::ErrorOf<std::invalid_argument>("srf-simulator.solid.a_fixed_object_takes_no", kind().c_str());
  object_physics_ = object;
  if (object.mass && !code_mass_) code_mass_ = mass;
  if (const double next = object.mass.value_or(code_mass_.value_or(mass)); next != mass) {
    const double before = mass;
    for (auto* geom : geoms_) geom->mass *= next / before;
    if (shell_) shell_->scale_mass(*world->physics(), next / before);
    if (limp_) limp_->scale_mass(*world->physics(), next / before);
    mass = next;
    if (!geoms_.empty()) {
      const bool solid = config_ || std::all_of(parts_.begin(), parts_.end(), [](const SolidPart& part) { return part.collides || part.shape == SolidShape::Mesh || !part.sensed; });
      if (solid) world->physics()->scale_body_mass(body, next / before);
      else world->physics()->changed();  // 안 부딪히는 조각의 1 g 은 그대로라 관성이 한 배율로 안 바뀐다
    }
  }
  apply_physics();
}

void Solid::apply_physics() {
  if (geoms_.empty() || world == nullptr) return;
  auto& physics = *world->physics();
  if (is_static) {
    if (object_physics_ == ObjectPhysics{} && !surface_set_) return;
    surface_set_ = true;
    for (auto* geom : geoms_) physics.set_surface_physics(geom, object_physics_);
    return;
  }
  ObjectPhysics object = merged(ObjectPhysics{world->ground_physics(), {}, {}}, object_physics_);
  if (jointed() && stiff()) object.torsional_friction.reset(), object.rolling_friction.reset();  // 굳힌 바퀴는 여럿이 디뎌 저절로 안 돈다: 닿는 자리마다 푸는 식이 6 → 3
  physics.set_object_physics(geoms_, object, config_.has_value(), object_physics_.friction.has_value(), shell_ == nullptr && (!limp_ || limp_->loose()), limp_ ? limp_->crush() : std::vector<double>{});  // 굳은 조각은 손이 닿기 전에 무르게 된다: 짝이 없어야 모델을 빨리 만든다
  if (shell_) shell_->set_grip(physics, object.grip_friction);
}

void Solid::attach(Physics& physics) {
  attached_ = true;
  static std::atomic<int> counter{0};
  mjsBody* holder = physics.world_body();
  Solid* base = jointed() ? (parent_->is_static ? parent_->anchor() : parent_) : is_static ? anchor() : nullptr;
  if (jointed() && base->holder_ == nullptr) base->detach(physics), base->attach(physics);  // 도는 중에 첫 자식이 붙었다
  if (is_static && base != this && base->holder_ != nullptr) holder = base->holder_;
  if (is_static && base == this && bears()) {
    holder = holder_ = mjs_addBody(physics.world_body(), nullptr);  // 원점에 있어 형상의 자리는 월드 자리 그대로
    mjs_setString(holder->name, (name + "/frame").c_str());
  }
  const double c = std::cos(pose.theta / 2.0), s = std::sin(pose.theta / 2.0);
  double total_volume = 0.0;
  for (const auto& part : parts_) {
    if (part.collides) total_volume += part.density * volume(part);
  }
  if (!is_static) {
    if (body.empty()) body = "solid_" + std::to_string(counter++);
    holder = holder_ = mjs_addBody(jointed() ? base->holder_ : physics.world_body(), nullptr);
    mjs_setString(holder->name, body.c_str());
    holder->pos[0] = pose.x, holder->pos[1] = pose.y, holder->pos[2] = 0.002;  // 몸 원점은 바닥 위 발자국 가운데
    holder->quat[0] = c, holder->quat[3] = s;
    if (config_ && (z != 0.0 || orientation[1] != 0.0 || orientation[2] != 0.0)) {  // 떠 있거나 기운 채로 저장한 자리 그대로
      holder->pos[2] = z;
      for (int i = 0; i < 4; ++i) holder->quat[i] = orientation[static_cast<std::size_t>(i)];
    }
    if (!jointed()) {
      mjs_setString(mjs_addFreeJoint(holder)->name, (body + "_free").c_str());
    } else {
      const JointConfig& spec = *config_->joint;
      const auto at = parent_->is_static ? target() : srf_engine::math::compose(transform_of(config_->pose), motion(spec));
      holder->pos[0] = at.translation.x, holder->pos[1] = at.translation.y, holder->pos[2] = at.translation.z;
      holder->quat[0] = at.rotation.w, holder->quat[1] = at.rotation.x, holder->quat[2] = at.rotation.y, holder->quat[3] = at.rotation.z;
      if (parent_->is_static) {  // 부모 · 자식은 안 부딪힌다 (URDF 와 같다). 부모가 고정이면 MuJoCo 가 스스로 빼지 않는다
        mjsExclude* pair = mjs_addExclude(physics.spec());
        mjs_setString(pair->bodyname1, (base->name + "/frame").c_str()), mjs_setString(pair->bodyname2, body.c_str());
      }
      if (spec.type != JointType::Fixed && !stiff()) {
        joint_ = mjs_addJoint(holder, nullptr);
        mjs_setString(joint_->name, (name + "/joint").c_str());
        joint_->type = spec.type == JointType::Prismatic ? mjJNT_SLIDE : mjJNT_HINGE;
        const double unit = joint_->type == mjJNT_HINGE && physics.spec()->compiler.degree ? 180.0 / kPi : 1.0;
        for (int i = 0; i < 3; ++i) joint_->axis[i] = spec.axis[static_cast<std::size_t>(i)];
        joint_->limited = spec.lower ? mjLIMITED_TRUE : mjLIMITED_FALSE;
        if (spec.lower) joint_->range[0] = *spec.lower * unit, joint_->range[1] = *spec.upper * unit;
        joint_->damping = spec.damping, joint_->frictionloss = spec.friction;
        joint_->ref = joint_->springref = spec.position * unit;  // 지금 놓은 자리가 이 값이다
        joint_->stiffness = spec.stiffness;
        if (config_->belt) joint_->armature = 1000.0;  // kg: 모터가 끈다. 가벼우면 옆 가드에 낀 물건이 벨트 전체를 늦춘다
      }
    }
  }
  const bool scanned = std::any_of(parts_.begin(), parts_.end(), [](const SolidPart& part) { return part.scan_mesh; });
  if (limp_) geoms_ = all_geoms_ = limp_->attach(physics, holder, body, mass);
  for (const auto& part : parts_) {
    if (limp_) break;  // 조각이 모양을 대신한다
    if (part.shape == SolidShape::Mesh ? !part.scan_mesh : !part.sensed) continue;  // 메시 · 겉모양 조각은 화면에만 (MuJoCo 형상이 늘면 물리 · 광선이 느려진다)
    mjsGeom* g = part.scan_mesh ? physics.add_mesh_geom(holder, *part.mesh) : mjs_addGeom(holder, nullptr);
    all_geoms_.push_back(g);
    g->size[0] = part.a;
    switch (part.shape) {
      case SolidShape::Box: g->type = mjGEOM_BOX, g->size[1] = part.b, g->size[2] = part.height / 2.0; break;
      case SolidShape::Cylinder: g->type = mjGEOM_CYLINDER, g->size[1] = part.height / 2.0; break;
      case SolidShape::Sphere: g->type = mjGEOM_SPHERE; break;
      case SolidShape::Capsule: g->type = mjGEOM_CAPSULE, g->size[1] = std::max(1e-4, part.height / 2.0 - part.a); break;
      case SolidShape::Mesh: break;
    }
    if (is_static) {  // 고정: 월드 몸에 직접 (자리와 방향을 geom 이 가진다). 이름을 붙여 두고 옮길 때 찾는다
      static std::atomic<int> geom_counter{0};
      const std::string name = "static_geom_" + std::to_string(geom_counter++);
      mjs_setString(g->name, name.c_str());
      const auto [pos, quat] = static_pose(part);
      for (int i = 0; i < 3; ++i) g->pos[i] = pos[static_cast<std::size_t>(i)];
      for (int i = 0; i < 4; ++i) g->quat[i] = quat[static_cast<std::size_t>(i)];
      static_geoms_.emplace_back(name, static_cast<std::size_t>(&part - parts_.data()));
    } else {
      g->pos[0] = part.x, g->pos[1] = part.y, g->pos[2] = part.z0 + part.height / 2.0;
      const auto q = part_quat(part.yaw, part.pitch);
      for (int i = 0; i < 4; ++i) g->quat[i] = q[static_cast<std::size_t>(i)];
      g->mass = part.collides ? mass * part.density * volume(part) / std::max(total_volume, 1e-9) : config_ ? 0.0 : 1e-3;  // 설정의 mass 는 물건 전체의 무게다
      g->friction[0] = 0.6;
    }
    // collides = false: 부딪히지는 않지만 (contype 0) 같은 group 에 둬서 라이다 · 깊이 카메라 광선은 맞는다 (천장 · 조명 · 모니터도 센서에는 보여야 한다)
    if (part.collides) geoms_.push_back(g);
    g->contype = part.collides ? kEnvironmentContype : 0;
    g->conaffinity = part.collides ? kEnvironmentConaffinity : 0;
    g->group = scanned && !part.visible ? kCollisionGroup : kEnvironmentGroup;
    if (shell_ && part.collides) g->contype = SoftShell::kCoreContype, g->conaffinity = SoftShell::kCoreConaffinity;  // 로봇과는 껍질이 닿는다
  }
  if (shell_) {
    const double skin = shell_->attach(physics, holder, body, mass);
    for (auto* geom : geoms_) geom->mass *= (mass - skin) / mass;
  }
  physics.changed();
  apply_physics();
  for (Solid* child : children_) if (child->fastened() && !child->attached_) child->world = world, child->attach(physics);  // 한 몸은 같은 걸음에
}

namespace {
// 바닥에 눕힌 곱하기 판 (접촉 그림자)
srf_simulator::RobotVisual contact_decal(const srf_engine::msgs::Transform& at, double size_x, double size_y, const char* texture, double darkness) {
  srf_simulator::RobotVisual v;
  v.type = RobotVisualType::Box;
  v.decal = true;
  v.size = {size_x, size_y, 0.0};
  v.transform = at;
  v.texture = texture_path(texture);
  const double k = 1.0 - darkness;  // 흰색 쪽으로 밀어 옅게
  v.color = {1.0, 1.0, 1.0};
  (void)k;
  return v;
}
}  // namespace

std::shared_ptr<const srf_simulator::Mesh> image_quad(double w, double h) {
  auto mesh = std::make_shared<srf_simulator::Mesh>();
  const float hw = static_cast<float>(w / 2.0), hh = static_cast<float>(h / 2.0);
  mesh->positions = {{0.0F, -hw, -hh}, {0.0F, hw, -hh}, {0.0F, hw, hh}, {0.0F, -hw, hh}};
  mesh->normals.assign(4, {1.0F, 0.0F, 0.0F});
  mesh->uvs = {{0.0F, 1.0F}, {1.0F, 1.0F}, {1.0F, 0.0F}, {0.0F, 0.0F}};
  mesh->indices = {0, 1, 2, 0, 2, 3};
  return mesh;
}

std::shared_ptr<const srf_simulator::Mesh> image_grid(double w, double h, int nx, int ny) {
  auto mesh = std::make_shared<srf_simulator::Mesh>();
  nx = std::max(1, nx), ny = std::max(1, ny);
  for (int j = 0; j <= ny; ++j)
    for (int i = 0; i <= nx; ++i) {
      const float u = static_cast<float>(i) / static_cast<float>(nx), t = static_cast<float>(j) / static_cast<float>(ny);
      mesh->positions.push_back({0.0F, static_cast<float>((u - 0.5) * w), static_cast<float>((t - 0.5) * h)});
      mesh->normals.push_back({1.0F, 0.0F, 0.0F});
      mesh->uvs.push_back({u, 1.0F - t});
    }
  const auto at = [nx](int i, int j) { return static_cast<std::uint32_t>(j * (nx + 1) + i); };
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i) mesh->indices.insert(mesh->indices.end(), {at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j), at(i + 1, j + 1), at(i, j + 1)});
  return mesh;
}

std::shared_ptr<const srf_simulator::Mesh> image_disc(double radius, double image_radius, int segments) {
  auto mesh = std::make_shared<srf_simulator::Mesh>();
  mesh->positions.push_back({0.0F, 0.0F, 0.0F});
  mesh->normals.push_back({0.0F, 0.0F, 1.0F});
  mesh->uvs.push_back({0.5F, 0.5F});
  for (int i = 0; i <= segments; ++i) {
    const double a = 2.0 * 3.14159265358979323846 * i / segments, c = std::cos(a), s = std::sin(a);
    mesh->positions.push_back({static_cast<float>(radius * c), static_cast<float>(radius * s), 0.0F});
    mesh->normals.push_back({0.0F, 0.0F, 1.0F});
    mesh->uvs.push_back({static_cast<float>(0.5 + image_radius * c), static_cast<float>(0.5 - image_radius * s)});
  }
  for (int i = 1; i <= segments; ++i) mesh->indices.insert(mesh->indices.end(), {0U, static_cast<std::uint32_t>(i), static_cast<std::uint32_t>(i + 1)});
  return mesh;
}

std::shared_ptr<const srf_simulator::Mesh> planar_uv(const srf_simulator::Mesh& source, double radius) {
  auto mesh = std::make_shared<srf_simulator::Mesh>(source);
  mesh->uvs.resize(mesh->positions.size());
  for (std::size_t i = 0; i < mesh->positions.size(); ++i)
    mesh->uvs[i] = {static_cast<float>(0.5 + mesh->positions[i][0] / (2.0 * radius)), static_cast<float>(0.5 - mesh->positions[i][1] / (2.0 * radius))};
  return mesh;
}

std::shared_ptr<const srf_simulator::Mesh> image_flat(double along_x, double along_y, bool up) {
  auto mesh = std::make_shared<srf_simulator::Mesh>();
  const float hx = static_cast<float>(along_x / 2.0), hy = static_cast<float>(along_y / 2.0), n = up ? 1.0F : -1.0F;
  // 그림 (v 세로 = 위가 +x). 위에서 내려다보면 화면 오른쪽이 −y, 아래에서 올려다보면 +y — 어느 쪽에서 보아도 그림이 뒤집히지 않게 y 를 고른다
  const float s = up ? -1.0F : 1.0F;
  mesh->positions = {{hx, -s * hy, 0.0F}, {hx, s * hy, 0.0F}, {-hx, s * hy, 0.0F}, {-hx, -s * hy, 0.0F}};
  mesh->normals.assign(4, {0.0F, 0.0F, n});
  mesh->uvs = {{0.0F, 0.0F}, {1.0F, 0.0F}, {1.0F, 1.0F}, {0.0F, 1.0F}};
  mesh->indices = {0, 2, 1, 0, 3, 2};  // 보는 쪽에서 반시계
  return mesh;
}

void Solid::emit_light(double x, double y, double z, Color color, double intensity, double range) {
  srf_simulator::Light light;
  light.position = {x, y, z};
  light.color = color;
  light.intensity = intensity;
  light.range = range;
  lights_.push_back(light);
}

void Solid::lights(std::vector<srf_simulator::Light>& out) const {
  if (lights_.empty()) return;
  srf_engine::msgs::Transform object;
  object.translation = {pose.x, pose.y, is_static ? base_z_ : z};
  object.rotation = srf_engine::math::from_yaw(pose.theta);
  for (auto light : lights_) {
    light.position = srf_engine::math::apply(object, light.position);
    out.push_back(light);
  }
}

void Solid::tick(double time, double dt) {
  if (world == nullptr || world->physics() == nullptr) return;
  if (!attached_) attach(*world->physics());
  else if (config_ && config_->path) follow_path(*config_->path, dt);
  if (limp_) loosen(*world->physics(), time);
  if (config_ && config_->belt) run_belt(*config_->belt, time, dt);
  if (config_ && config_->joint && (config_->joint->walk || config_->shape(seed).animation)) swing(*config_->joint, time, dt);
  else if (config_ && config_->shape(seed).animation) animate(time, dt);
}

bool Solid::pierced(const std::array<double, 3>& from, const std::array<double, 3>& to) const {
  if (!limp_) return false;
  double back[4];
  mju_negQuat(back, orientation.data());
  const auto inside = [&](const std::array<double, 3>& at) {
    const double out[3] = {at[0] - pose.x, at[1] - pose.y, at[2] - z};
    std::array<double, 3> own;
    mju_rotVecQuat(own.data(), out, back);
    return own;
  };
  return limp_->crosses(parts_, inside(from), inside(to));
}

void Solid::loosen(Physics& physics, double time) {
  constexpr double kNear = 0.10, kLeft = 0.5;  // m: 손가락의 몸은 손끝보다 9 cm 뒤다 · s: 떨어지는 동안은 무르게 둔다
  const auto [low, high] = limp_->box();
  for (const int grip : physics.grips()) {
    const double* at = physics.data()->xpos + 3 * grip;
    double here[3], from[3] = {at[0] - pose.x, at[1] - pose.y, at[2] - z}, off = 0.0;
    double back[4];
    mju_negQuat(back, orientation.data()), mju_rotVecQuat(here, from, back);
    for (std::size_t k = 0; k < 3; ++k) off = std::hypot(off, std::max({low[k] - here[k], here[k] - high[k], 0.0}));
    if (off < kNear) hand_at_ = time;
  }
  const bool loose = time - hand_at_ < kLeft;
  if (loose == limp_->loose()) return;
  const std::string same = body;  // 이름이 같아야 떠 있는 관절의 빠르기가 이어진다
  detach(physics);
  limp_->set_loose(loose), body = same;
  attach(physics);
}

void Solid::sync(const Physics& physics) {
  WorldObject::sync(physics);
  if (limp_) limp_->sync(physics);
  if (!shell_) return;
  shell_->sync(physics, [this](const Press& press) { return kept_after(press); });
  double changed = 0.0;
  for (std::size_t i = 0; i < 16; ++i) changed = std::max(changed, std::abs(shell_->moved()[i] - bent_for_[i]));
  if (!shell_->bent()) {
    bent_.clear();
  } else if (bent_.empty() || changed > 0.0002) {
    bent_.clear(), bent_for_ = shell_->moved();
    for (const auto& part : parts_) bent_.push_back(part.visible ? dented(part) : nullptr);
  }
}

double Solid::kept_after(const Press& press) const {
  const SoftConfig& soft = shell_->config();
  double kept = press.kept;
  if (std::abs(press.moved - kept) > *soft.yield) kept = press.moved - std::copysign(*soft.yield, press.moved - kept);
  const double least = soft.residue.value_or(0.0) * std::abs(press.deepest);  // 펴도 이만큼은 남는다
  return kept * press.deepest < 0.0 || std::abs(kept) >= least ? kept : std::copysign(least, press.deepest);
}

std::shared_ptr<const Mesh> Solid::dented(const SolidPart& part) const { return shell_->bend(part); }

void Solid::visuals(std::vector<RobotVisual>& out) const {
  srf_engine::msgs::Transform object;
  object.translation = {pose.x, pose.y, is_static ? base_z_ : z};
  object.rotation = is_static ? srf_engine::math::from_yaw(pose.theta)
                              : srf_engine::msgs::Quaternion{orientation[1], orientation[2], orientation[3], orientation[0]};
  // 접촉 그림자: 바닥 (마루 윗면 3 mm) 바로 위에 눕힌 판
  if (contact_shadow_ != ContactShadow::None && (is_static ? base_z_ : z) < 0.05) {
    double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
    for (const auto& part : parts_) {
      if (part.shape == SolidShape::Mesh || part.z0 > 0.03 || (!part.collides && part.visible)) continue;  // 바닥에 닿는 충돌 부품만
      const double r = part.shape == SolidShape::Box ? std::hypot(part.a, part.b) : part.a;
      const double ax = part.shape == SolidShape::Box ? std::fabs(std::cos(part.yaw)) * part.a + std::fabs(std::sin(part.yaw)) * part.b : r;
      const double ay = part.shape == SolidShape::Box ? std::fabs(std::sin(part.yaw)) * part.a + std::fabs(std::cos(part.yaw)) * part.b : r;
      x0 = std::min(x0, part.x - ax), x1 = std::max(x1, part.x + ax), y0 = std::min(y0, part.y - ay), y1 = std::max(y1, part.y + ay);
    }
    if (x1 > x0) {
      srf_engine::msgs::Transform flat;
      flat.translation = {pose.x, pose.y, 0.007};  // 마루 윗면 (3 mm) 보다 4 mm 위 — 깊이 정밀도로 마루에 가려지지 않게
      flat.rotation = srf_engine::math::from_yaw(pose.theta);
      if (contact_shadow_ == ContactShadow::Edge) {  // 벽: 양쪽 면 아래 띠
        for (const double side : {y0, y1}) {
          srf_engine::msgs::Transform local{{(x0 + x1) / 2.0, side, 0.0}, {0, 0, 0, 1}};
          out.push_back(contact_decal(srf_engine::math::compose(flat, local), x1 - x0, 0.5, "contact_edge.png", 0.6));
        }
      } else {
        const double grow = 0.12 + 0.15 * std::max(0.0, height - 0.5) / 2.0;  // 키 큰 것은 그림자가 조금 더 번진다
        srf_engine::msgs::Transform local{{(x0 + x1) / 2.0, (y0 + y1) / 2.0, 0.0}, {0, 0, 0, 1}};
        out.push_back(contact_decal(srf_engine::math::compose(flat, local), x1 - x0 + 2.0 * grow, y1 - y0 + 2.0 * grow, "contact_shadow.png", 0.6));
      }
    }
  }
  for (const auto& part : parts_) {
    if (!part.visible) continue;
    RobotVisual v;
    switch (part.shape) {
      case SolidShape::Box: v.type = RobotVisualType::Box; break;
      case SolidShape::Cylinder: v.type = RobotVisualType::Cylinder; break;
      case SolidShape::Sphere: v.type = RobotVisualType::Sphere; break;
      case SolidShape::Capsule: v.type = RobotVisualType::Capsule; break;
      case SolidShape::Mesh: v.type = RobotVisualType::Mesh, v.mesh = config_ && config_->belt ? belt_now(part) : part.mesh; break;
    }
    if (const auto i = static_cast<std::size_t>(&part - parts_.data()); i < bent_.size() && bent_[i]) v.type = RobotVisualType::Mesh, v.mesh = bent_[i];
    if (limp_) if (auto bent = limp_->bend(parts_, static_cast<std::size_t>(&part - parts_.data()))) v.mesh = std::move(bent);
    v.color = part.color;
    v.overhead = part.overhead;
    // 실제 물건은 모두 질감이 있다: 그림을 안 정한 부품은 밝고 무늬 없는 플라스틱 질감 (미세 굴곡 · 거칠기) 에 색을 곱한다
    v.texture = texture_path(part.surface.texture.empty() ? std::string("plastic_1") : part.surface.texture);
    v.texture_size = part.surface.texture.empty() ? 0.3 : part.surface.size;
    v.gloss = part.surface.gloss;
    v.opacity = part.surface.opacity;
    v.contrast = part.surface.contrast;
    v.roughness = part.surface.roughness;
    v.metallic = part.surface.metallic;
    v.emission = part.emission;
    if (part.shape == SolidShape::Box) v.size = {2 * part.a, 2 * part.b, part.height};
    else v.radius = part.a, v.length = part.height;  // 구는 radius 만 쓴다
    srf_engine::msgs::Transform local;
    local.translation = {part.x, part.y, part.shape == SolidShape::Mesh ? part.z0 : part.z0 + part.height / 2.0};
    const auto q = part_quat(part.yaw, part.pitch);
    local.rotation = {q[1], q[2], q[3], q[0]};
    v.transform = srf_engine::math::compose(object, local);
    out.push_back(v);
  }
  if (config_ && config_->belt) belt_seam(out);
}

}  // namespace srf_simulator
