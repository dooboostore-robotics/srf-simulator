#include "srf_simulator/robots/arm.hpp"
#include "srf_engine/util/i18n/error.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <set>
#include <utility>
#include <vector>

#include "srf_simulator/robots/arm_collision.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_simulator/objects/urdf/urdf_object.hpp"

namespace srf_simulator::robots {

namespace i18n = srf_engine::i18n;

namespace {

// 위치 모터: kp · (목표 − q) − kv · q̇, 힘 한계
void add_position_motor(mjSpec* spec, const std::string& name, const std::string& joint, const MotorConfig& motor) {
  mjsActuator* a = mjs_addActuator(spec, nullptr);
  mjs_setString(a->name, name.c_str());
  mjs_setString(a->target, joint.c_str());
  a->trntype = mjTRN_JOINT;
  a->gaintype = mjGAIN_FIXED;
  a->biastype = mjBIAS_AFFINE;
  a->gainprm[0] = motor.gain;
  a->biasprm[0] = 0.0;
  a->biasprm[1] = -motor.gain;
  a->biasprm[2] = -motor.speed_gain;
  a->forcelimited = 1;
  a->forcerange[0] = -motor.max_force;
  a->forcerange[1] = motor.max_force;
}

}  // namespace

Arm::Arm(const ArmConfig& config, const std::string& urdf_path, std::string trunk, const Packages& packages) : config_(config), trunk_(std::move(trunk)) {
  for (const auto& [name, motor] : config_.joints) names_.push_back(name);
  if (config_.gripper) {
    const auto joints = joints_of_links(urdf_path);
    for (const auto& finger : {config_.gripper->left, config_.gripper->right})
      if (joints.count(finger) == 0) throw i18n::Error("srf-simulator.arm.arm_gripper_the_link_is", finger.c_str());
    names_.push_back(joints.at(config_.gripper->left)), right_joint_ = joints.at(config_.gripper->right);
  }
  std::ifstream stream(urdf_path);
  std::stringstream text;
  text << stream.rdbuf();
  const auto urdf = srf_engine::parse_urdf(text.str());
  for (const auto& name : names_) {
    const auto joint = std::find_if(urdf.joints.begin(), urdf.joints.end(), [&](const auto& one) { return one.name == name; });
    if (joint == urdf.joints.end()) throw i18n::Error("srf-simulator.arm.arm_joints_the_urdf_has", name.c_str());
    lower_.push_back(joint->lower), upper_.push_back(joint->upper);
  }
  for (Joints* values : {&manual_position_, &manual_target_, &controller_position_, &controller_target_, &measured_, &velocity_, &effort_}) values->assign(names_.size(), 0.0);
  torque_.assign(names_.size(), true);
  profile_q_.assign(joint_count(), 0.0), profile_v_.assign(joint_count(), 0.0);
  if (config_.srdf.empty()) return;
  try {
    collision_ = std::make_unique<ArmCollision>(urdf_path, config_.srdf, packages);
  } catch (const std::exception& error) {
    std::fputs(i18n::text("srf-simulator.arm.arm_no_collision_model_running", i18n::local_message(error).c_str()).c_str(), stderr);
  }
}

std::map<std::string, double> Arm::named(const Joints& q) const {
  std::map<std::string, double> out;
  for (std::size_t i = 0; i < names_.size(); ++i) out[names_[i]] = q[i];
  if (config_.gripper) out[right_joint_] = q.back();
  return out;
}

Arm::Joints Arm::full(const Joints& joints) const {
  Joints out = joints;
  out.resize(names_.size(), std::numeric_limits<double>::quiet_NaN());
  return out;
}

Arm::~Arm() = default;

void Arm::prepare_body(mjSpec* robot) {
  for (const auto& [name, motor] : config_.joints)
    if (mjsJoint* j = mjs_asJoint(mjs_findElement(robot, mjOBJ_JOINT, name.c_str())); j != nullptr && motor.armature) j->armature = *motor.armature;
  if (!config_.gripper) return;
  const GripperConfig& hand = *config_.gripper;
  const auto first_geom = [&](const char* link) -> mjsGeom* {
    mjsBody* b = mjs_findBody(robot, link);
    return b ? mjs_asGeom(mjs_firstChild(b, mjOBJ_GEOM, false)) : nullptr;
  };
  // 손가락 충돌: 메시 (gripper_*_palm.stl) 는 MuJoCo 가 볼록 껍질로 바꾼다 — 가장 안쪽이 끝이 아니라 뿌리 (x 0, y −12 mm) 라 껍질의 안쪽 면이
  //   뿌리에서 끝으로 벌어지는 쐐기가 됐고, 끝으로 쥔 원통 (캔 · 페트) 이 경사를 타고 손끝 밖으로 빠졌다 (2026-12-13: 잡았다가 놓친다).
  //   → 메시는 충돌에서 빼고 (보이는 모양은 그대로), 실제로 물체에 닿는 손가락 끝 (x 35 ~ 65 mm) 의 안쪽 면 (y = 0, 서로 마주 본다) 에 평평한 상자 패드를 둔다
  for (const auto& [finger, inward] : {std::pair{hand.left.c_str(), 1.0}, std::pair{hand.right.c_str(), -1.0}}) {
    mjsBody* body = mjs_findBody(robot, finger);
    if (mjsGeom* g = first_geom(finger)) g->contype = g->conaffinity = 0;
    if (body == nullptr) continue;
    mjsGeom* pad = mjs_addGeom(body, nullptr);
    pad->type = mjGEOM_BOX;
    for (int i = 0; i < 3; ++i) pad->size[i] = hand.pad_size[static_cast<std::size_t>(i)] / 2.0;
    pad->pos[0] = hand.pad_x, pad->pos[1] = inward * pad->size[1], pad->pos[2] = 0.0;  // 안쪽 면이 y = 0 (왼쪽은 +y 쪽으로 두께, 오른쪽은 −y)
    pad->contype = kRobotContype;
    pad->conaffinity = kRobotConaffinity;
    pad->group = kRobotGroup;
    pad->condim = 4;  // 비틀림 마찰까지 — 쥔 물체가 손가락 사이에서 돌지 않게
    pad->friction[0] = hand.pad_friction;
    pad->friction[1] = hand.pad_twist_friction;
    pad->solref[0] = hand.pad_contact_time;  // 단단한 접촉 (기본 0.02 는 물러서 조이면 파고들었다가 튕겨 낸다)
    pad->mass = 0.0;
    pad->density = 0.0;
  }
  // 그리퍼 손가락 한계 (URDF 의 −10 ~ 19 mm) 를 단단히: 기본 한계 (solref 0.02) 는 물러서 쥐는 힘에 −15 mm 까지 넘어갔다 —
  //   두 손가락이 엇갈려 종이팩 속심 안에 들어가고, 열어도 (10 N) 접촉이 손가락을 붙잡아 종이팩이 안 떨어졌다 (2026-12-14)
  for (const auto& name : {names_.back(), right_joint_}) {
    if (mjsJoint* j = mjs_asJoint(mjs_findElement(robot, mjOBJ_JOINT, name.c_str()))) {
      j->limited = mjLIMITED_TRUE;
      j->solref_limit[0] = hand.pad_contact_time;  // 패드 · 속심 접촉과 같은 단단함
      j->solimp_limit[0] = 0.99, j->solimp_limit[1] = 0.999;
    }
  }
}

void Arm::add_grip_bodies(Physics& physics) const {
  if (!config_.gripper) return;
  for (const auto& finger : {config_.gripper->left, config_.gripper->right}) physics.add_grip_body(name_prefix_ + finger);
}

void Arm::add_motors(mjSpec* world) {
  for (const auto& [name, motor] : config_.joints) add_position_motor(world, name_prefix_ + name, name_prefix_ + name, motor);
  if (!config_.gripper) return;
  add_position_motor(world, name_prefix_ + "gripper_left", name_prefix_ + names_.back(), config_.gripper->motor);
  add_position_motor(world, name_prefix_ + "gripper_right", name_prefix_ + right_joint_, config_.gripper->motor);
}

void Arm::tick(Physics* physics, double dt) {
  Joints target;
  std::vector<bool> torque;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    torque = torque_;
    for (std::size_t i = 0; i < torque.size(); ++i)  // 꺼진 동안 목표가 잰 자세를 따라다닌다 → 켜면 그 자리를 지킨다 (튀지 않는다)
      if (!torque[i]) manual_position_[i] = manual_target_[i] = controller_position_[i] = controller_target_[i] = measured_[i];
    auto& position = manual_ ? manual_position_ : controller_position_;
    auto next = position;
    if (manual_) {
      step_towards(next, manual_target_, dt);
    } else {
      next = controller_target_;
    }
    move(position, next);  // 자기 몸에 닿는 명령은 멈춘다 (물리에서 로봇끼리는 부딪히지 않는다)
    target = position;
    if (physics == nullptr) measured_ = target;  // 물리 없는 월드: 명령한 곳에 그대로
  }
  if (physics == nullptr || physics->model() == nullptr) return;
  mjData* d = physics->data();
  const auto set = [&](const std::string& name, double value, bool on) {
    physics->enable_actuator(name, on);
    if (const int id = physics->actuator(name); id >= 0) d->ctrl[id] = value;
  };
  // 실기 모터처럼 목표로 바로 뛰지 않고 프로파일 (최대 속도 · 가속) 로 간 목표를 모터에 준다
  for (std::size_t i = 0; i < joint_count(); ++i) {
    if (!profiled_ || !torque[i]) {
      const int j = physics->joint(name_prefix_ + names_[i]);
      profile_q_[i] = j >= 0 ? d->qpos[physics->model()->jnt_qposadr[j]] : target[i];
      profile_v_[i] = 0.0;
    }
    const double error = target[i] - profile_q_[i];
    const double want = std::clamp(std::copysign(std::sqrt(2.0 * config_.profile_acceleration * std::abs(error)), error), -config_.profile_speed, config_.profile_speed);  // 이 속도면 감속해서 딱 선다
    profile_v_[i] += std::clamp(want - profile_v_[i], -config_.profile_acceleration * dt, config_.profile_acceleration * dt);
    if (profile_v_[i] * error >= 0.0 && std::abs(error) <= std::abs(profile_v_[i]) * dt) {
      profile_q_[i] = target[i];  // 이번 step 에 닿는다
      profile_v_[i] = 0.0;
    } else {
      profile_q_[i] += profile_v_[i] * dt;
    }
    set(name_prefix_ + names_[i], profile_q_[i], torque[i]);
  }
  profiled_ = true;
  if (!config_.gripper) return;
  set(name_prefix_ + "gripper_left", target.back(), torque.back());
  set(name_prefix_ + "gripper_right", target.back(), torque.back());
}

void Arm::sync(const Physics& physics, World* world, const WorldObject* self) {
  const mjModel* m = physics.model();
  const mjData* d = physics.data();
  if (m == nullptr) return;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < names_.size(); ++i) {
      const int j = physics.joint(name_prefix_ + names_[i]);
      measured_[i] = j >= 0 ? d->qpos[m->jnt_qposadr[j]] : 0.0;
      velocity_[i] = j >= 0 ? d->qvel[m->jnt_dofadr[j]] : 0.0;
      const int a = physics.actuator(name_prefix_ + (i < joint_count() ? names_[i] : "gripper_left"));
      effort_[i] = a >= 0 ? d->actuator_force[a] : 0.0;
    }
  }
  // 쥐었나: 두 손가락이 다 닿은 물체. 상판에 실렸나: 몸통 위 8 cm 넘게 닿은 물체
  if (!config_.gripper) return;
  const int left = physics.body(name_prefix_ + config_.gripper->left), right = physics.body(name_prefix_ + config_.gripper->right);
  const int base_link = physics.body(name_prefix_ + trunk_);
  std::map<int, std::pair<bool, bool>> fingers;
  std::set<int> on_deck;
  // 접촉한 몸: geom 이면 그 몸, 물품 껍질 (flex, 노드로 움직임) 이면 노드의 부모 = 물품 몸
  const auto contact_body = [&](const mjContact& con, int side) {
    if (con.geom[side] >= 0) return m->geom_bodyid[con.geom[side]];
    const int f = con.flex[side];
    if (f < 0 || m->flex_nodenum[f] == 0) return -1;
    return m->body_parentid[m->flex_nodebodyid[m->flex_nodeadr[f]]];
  };
  for (int c = 0; c < d->ncon; ++c) {
    const int b1 = contact_body(d->contact[c], 0), b2 = contact_body(d->contact[c], 1);
    for (const auto& [mine, other] : {std::pair{b1, b2}, std::pair{b2, b1}}) {
      if (mine == left) fingers[other].first = true;
      if (mine == right) fingers[other].second = true;
      if (mine == base_link) on_deck.insert(other);
    }
  }
  bool gripping = false;
  if (world != nullptr) {
    for (auto& object : world->objects()) {
      if (!object || object.get() == self || object->body.empty() || !object->graspable) continue;
      const int id = physics.body(object->body);
      const auto f = fingers.find(id);
      object->held = f != fingers.end() && f->second.first && f->second.second;
      object->on_robot = !object->held && on_deck.count(id) > 0 && object->z > 0.08;
      gripping = gripping || object->held;
    }
  }
  gripping_ = gripping;
}

std::array<double, 3> Arm::tcp_world(const Physics* physics) const {
  if (physics == nullptr || physics->model() == nullptr) return {0.0, 0.0, 0.0};
  const auto p = physics->body_pose(physics->body(name_prefix_ + config_.tool));
  return {p.x, p.y, p.z};
}

void Arm::start_at(const std::vector<std::optional<double>>& joints) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (!joints[i]) continue;
    manual_position_[i] = manual_target_[i] = controller_position_[i] = controller_target_[i] = measured_[i] = *joints[i];
    profiled_ = false;  // 다음 tick 에 잰 자리에서 다시 시작한다
  }
}

void Arm::release_all() {
  // 물리에서는 놓을 것이 없다 (쥔 것은 손가락 마찰로만 붙어 있다). 월드 물체를 지우기 전 표시만 지운다
  gripping_ = false;
}

void Arm::set_manual(bool manual) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (manual_ == manual) return;
  manual_ = manual;
  if (manual_) {
    manual_position_ = controller_position_;
    manual_target_ = manual_position_;
  } else {
    controller_position_ = manual_position_;
    controller_target_ = controller_position_;
  }
}

bool Arm::manual() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return manual_;
}

void Arm::set_target(const Joints& target) {
  std::lock_guard<std::mutex> lock(mutex_);
  manual_ = true;
  const Joints wanted = full(target);
  for (std::size_t i = 0; i < wanted.size(); ++i) if (std::isfinite(wanted[i])) manual_target_[i] = wanted[i];
}

Arm::Joints Arm::target() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return manual_ ? manual_target_ : controller_target_;
}

void Arm::set_controller_target(const Joints& target) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (manual_) return;
  const Joints wanted = full(target);
  for (std::size_t i = 0; i < wanted.size(); ++i) {
    if (std::isfinite(wanted[i])) controller_target_[i] = wanted[i];  // NaN = 이 관절 명령 없음 (실기 모터 보드와 같이 그대로)
  }
}

void Arm::set_torque(bool enabled) {
  std::lock_guard<std::mutex> lock(mutex_);
  torque_.assign(names_.size(), enabled);
}

void Arm::set_torque(std::size_t joint, bool enabled) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (joint < torque_.size()) torque_[joint] = enabled;
}

mounts::ArmState Arm::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  mounts::ArmState state;
  state.position.assign(measured_.begin(), measured_.end());
  state.velocity.assign(velocity_.begin(), velocity_.end());
  state.effort.assign(effort_.begin(), effort_.end());
  state.gripping = gripping_.load();
  state.grip_force_limit = config_.gripper ? config_.gripper->motor.max_force : 0.0;
  return state;
}

void Arm::add_joint_positions(std::map<std::string, double>& joints) const {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [name, value] : named(measured_)) joints[name] = value;  // 물리에서 잰 관절 (명령이 아니라 실제로 간 곳)
}

std::string Arm::blocked_by() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return blocked_by_;
}

void Arm::step_towards(Joints& position, const Joints& target, double dt) const {
  for (std::size_t i = 0; i < position.size(); ++i) {
    const double max_step = (i == joint_count() ? config_.gripper->hand_speed : config_.hand_speed) * dt;
    position[i] += std::clamp(target[i] - position[i], -max_step, max_step);
  }
}

void Arm::move(Joints& position, const Joints& next) {
  if (!collision_) {
    position = next;
    return;
  }
  // 이미 닿아 있던 쌍 (시작 자세 · 접은 자세) 은 허용하고, 새로 닿는 쌍이 생기는 자세로는 가지 않는다.
  // ponytail: 이미 닿은 쌍 안에서 더 파고드는 것은 못 막는다 (침투 깊이를 안 잰다).
  // 바닥은 물리가 실제 접촉으로 받친다 → 여기서는 자기 몸끼리만 (바닥을 막으면 손끝이 바닥 가까이에서 멈춰 누운 물체를 못 쥐었다)
  const auto self = [&](const Joints& q) {
    auto all = collision_->contacts(named(q));
    all.erase(std::remove_if(all.begin(), all.end(), [](const ArmCollision::Contact& c) { return c.a == "floor" || c.b == "floor"; }), all.end());
    return all;
  };
  std::set<std::string> allowed;
  for (const auto& contact : self(position)) allowed.insert(contact.a + "↔" + contact.b);
  std::vector<ArmCollision::Contact> blocking;
  const auto free = [&](const Joints& q) {
    std::vector<ArmCollision::Contact> fresh;
    for (const auto& contact : self(q)) {
      if (allowed.count(contact.a + "↔" + contact.b) == 0) fresh.push_back(contact);
    }
    if (fresh.empty()) return true;
    blocking = std::move(fresh);
    return false;
  };
  // 한 번에 크게 움직이면 얇은 부품을 뚫고 지나가므로 관절 0.02 rad (그리퍼 2 mm) 씩 나눠 본다
  int steps = 1;
  for (std::size_t i = 0; i < names_.size(); ++i) steps = std::max(steps, static_cast<int>(std::ceil(std::abs(next[i] - position[i]) / (i == joint_count() ? 0.002 : 0.02))));
  bool blocked = false;
  const auto start = position;
  for (int k = 1; k <= steps; ++k) {
    Joints candidate(names_.size());
    for (std::size_t i = 0; i < names_.size(); ++i) candidate[i] = start[i] + (next[i] - start[i]) * k / steps;
    if (free(candidate)) {
      position = candidate;
      continue;
    }
    // 막힌 관절만 멈추고 나머지는 계속 (실기에서도 닿은 서보만 걸린다)
    blocked = true;
    for (std::size_t i = 0; i < names_.size(); ++i) {
      auto one = position;
      one[i] = candidate[i];
      if (one[i] != position[i] && free(one)) position = one;
    }
  }
  const std::string by = blocked ? to_string(blocking) : std::string{};
  if (by != blocked_by_ && !by.empty()) std::fputs(i18n::text("srf-simulator.arm.arm_stopped_the_arm_would", by.c_str()).c_str(), stderr);
  blocked_by_ = by;
}

}  // namespace srf_simulator::robots
