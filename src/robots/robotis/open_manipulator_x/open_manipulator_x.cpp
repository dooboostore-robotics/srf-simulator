#include "srf_simulator/robots/robotis/open_manipulator_x/open_manipulator_x.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <utility>
#include <vector>

#include "srf_simulator/robots/arm_collision.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"

namespace srf_simulator::robots::robotis {

namespace {

constexpr const char* kJoints[4] = {"joint1", "joint2", "joint3", "joint4"};

std::map<std::string, double> arm_joints(const OpenManipulatorX::Joints& q) {
  return {{"joint1", q[0]}, {"joint2", q[1]}, {"joint3", q[2]}, {"joint4", q[3]}, {"gripper_left_joint", q[4]}, {"gripper_right_joint", q[4]}};
}

// 위치 모터: kp · (목표 − q) − kv · q̇, 힘 한계
void add_position_motor(mjSpec* spec, const char* name, const char* joint, double kp, double kv, double force) {
  mjsActuator* a = mjs_addActuator(spec, nullptr);
  mjs_setString(a->name, name);
  mjs_setString(a->target, joint);
  a->trntype = mjTRN_JOINT;
  a->gaintype = mjGAIN_FIXED;
  a->biastype = mjBIAS_AFFINE;
  a->gainprm[0] = kp;
  a->biasprm[0] = 0.0;
  a->biasprm[1] = -kp;
  a->biasprm[2] = -kv;
  a->forcelimited = 1;
  a->forcerange[0] = -force;
  a->forcerange[1] = force;
}

}  // namespace

OpenManipulatorX::OpenManipulatorX(const std::string& urdf_path, const std::string& srdf_path) {
  if (urdf_path.empty() || srdf_path.empty()) return;
  try {
    collision_ = std::make_unique<ArmCollision>(urdf_path, srdf_path);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[open_manipulator_x] 충돌 모델을 만들지 못했다 (충돌 검사 없이 돈다): %s\n", error.what());
  }
}

OpenManipulatorX::~OpenManipulatorX() = default;

std::string OpenManipulatorX::default_urdf() { return robots_directory() + "/robotis/open_manipulator_x_description/urdf/open_manipulator_x.urdf"; }

void OpenManipulatorX::prepare_body(mjSpec* robot) {
  const auto first_geom = [&](const char* link) -> mjsGeom* {
    mjsBody* b = mjs_findBody(robot, link);
    return b ? mjs_asGeom(mjs_firstChild(b, mjOBJ_GEOM, false)) : nullptr;
  };
  // 손가락 충돌: 메시 (gripper_*_palm.stl) 는 MuJoCo 가 볼록 껍질로 바꾼다 — 가장 안쪽이 끝이 아니라 뿌리 (x 0, y −12 mm) 라 껍질의 안쪽 면이
  //   뿌리에서 끝으로 벌어지는 쐐기가 됐고, 끝으로 쥔 원통 (캔 · 페트) 이 경사를 타고 손끝 밖으로 빠졌다 (2026-12-13: 잡았다가 놓친다).
  //   → 메시는 충돌에서 빼고 (보이는 모양은 그대로), 실제로 물체에 닿는 손가락 끝 (x 35 ~ 65 mm) 의 안쪽 면 (y = 0, 서로 마주 본다) 에 평평한 상자 패드를 둔다
  for (const auto& [finger, inward] : {std::pair{"gripper_left_link", 1.0}, std::pair{"gripper_right_link", -1.0}}) {
    mjsBody* body = mjs_findBody(robot, finger);
    if (mjsGeom* g = first_geom(finger)) g->contype = g->conaffinity = 0;
    if (body == nullptr) continue;
    mjsGeom* pad = mjs_addGeom(body, nullptr);
    pad->type = mjGEOM_BOX;
    pad->size[0] = 0.015, pad->size[1] = 0.004, pad->size[2] = 0.012;     // 길이 30 · 두께 8 · 높이 24 mm
    pad->pos[0] = 0.050, pad->pos[1] = inward * 0.004, pad->pos[2] = 0.0;  // 안쪽 면이 y = 0 (왼쪽은 +y 쪽으로 두께, 오른쪽은 −y)
    pad->contype = kRobotContype;
    pad->conaffinity = kRobotConaffinity;
    pad->group = kRobotGroup;
    pad->condim = 4;  // 비틀림 마찰까지 — 쥔 물체가 손가락 사이에서 돌지 않게
    pad->friction[0] = 1.0;
    pad->friction[1] = 0.01;
    pad->solref[0] = 0.005;  // 단단한 접촉 (기본 0.02 는 물러서 조이면 파고들었다가 튕겨 낸다)
    pad->mass = 0.0;
    pad->density = 0.0;
  }
  // 그리퍼 손가락 한계 (URDF 의 −10 ~ 19 mm) 를 단단히: 기본 한계 (solref 0.02) 는 물러서 쥐는 힘에 −15 mm 까지 넘어갔다 —
  //   두 손가락이 엇갈려 종이팩 속심 안에 들어가고, 열어도 (10 N) 접촉이 손가락을 붙잡아 종이팩이 안 떨어졌다 (2026-12-14)
  for (const char* name : {"gripper_left_joint", "gripper_right_joint"}) {
    if (mjsJoint* j = mjs_asJoint(mjs_findElement(robot, mjOBJ_JOINT, name))) {
      j->limited = mjLIMITED_TRUE;
      j->solref_limit[0] = 0.005;  // 패드 · 속심 접촉과 같은 단단함
      j->solimp_limit[0] = 0.99, j->solimp_limit[1] = 0.999;
    }
  }
}

void OpenManipulatorX::add_grip_bodies(Physics& physics) const {
  for (const char* finger : {"gripper_left_link", "gripper_right_link"}) physics.add_grip_body(name_prefix_ + finger);
}

void OpenManipulatorX::add_motors(mjSpec* world) {
  for (const char* joint : kJoints) add_position_motor(world, (name_prefix_ + joint).c_str(), (name_prefix_ + joint).c_str(), kArmKp, kArmKv, kArmStallTorque);
  add_position_motor(world, (name_prefix_ + "gripper_left").c_str(), (name_prefix_ + "gripper_left_joint").c_str(), kGripKp, kGripKv, kGripForce);
  add_position_motor(world, (name_prefix_ + "gripper_right").c_str(), (name_prefix_ + "gripper_right_joint").c_str(), kGripKp, kGripKv, kGripForce);
}

void OpenManipulatorX::tick(Physics* physics, double dt) {
  Joints target{};
  bool torque = true;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    torque = torque_;
    if (!torque) {  // 꺼진 동안 목표가 잰 자세를 따라다닌다 → 켜면 그 자리를 지킨다 (튀지 않는다)
      manual_position_ = manual_target_ = controller_position_ = controller_target_ = measured_;
      profiled_ = false;
    }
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
  const auto set = [&](const std::string& name, double value) {
    physics->enable_actuator(name, torque);
    if (const int id = physics->actuator(name); id >= 0) d->ctrl[id] = value;
  };
  // 실기 XM430 처럼 목표로 바로 뛰지 않고 프로파일 (최대 속도 · 가속) 로 간 목표를 모터에 준다
  for (std::size_t i = 0; i < 4; ++i) {
    if (!profiled_) {
      const int j = physics->joint(name_prefix_ + kJoints[i]);
      profile_q_[i] = j >= 0 ? d->qpos[physics->model()->jnt_qposadr[j]] : target[i];
      profile_v_[i] = 0.0;
    }
    const double error = target[i] - profile_q_[i];
    const double want = std::clamp(std::copysign(std::sqrt(2.0 * kProfileAccel * std::abs(error)), error), -kProfileVelocity, kProfileVelocity);  // 이 속도면 감속해서 딱 선다
    profile_v_[i] += std::clamp(want - profile_v_[i], -kProfileAccel * dt, kProfileAccel * dt);
    if (profile_v_[i] * error >= 0.0 && std::abs(error) <= std::abs(profile_v_[i]) * dt) {
      profile_q_[i] = target[i];  // 이번 step 에 닿는다
      profile_v_[i] = 0.0;
    } else {
      profile_q_[i] += profile_v_[i] * dt;
    }
    set(name_prefix_ + kJoints[i], profile_q_[i]);
  }
  profiled_ = torque;
  set(name_prefix_ + "gripper_left", target[4]);
  set(name_prefix_ + "gripper_right", target[4]);
}

void OpenManipulatorX::sync(const Physics& physics, World* world, const WorldObject* self) {
  const mjModel* m = physics.model();
  const mjData* d = physics.data();
  if (m == nullptr) return;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string names[5] = {name_prefix_ + "joint1", name_prefix_ + "joint2", name_prefix_ + "joint3", name_prefix_ + "joint4", name_prefix_ + "gripper_left_joint"};
    const std::string motors[5] = {name_prefix_ + "joint1", name_prefix_ + "joint2", name_prefix_ + "joint3", name_prefix_ + "joint4", name_prefix_ + "gripper_left"};
    for (std::size_t i = 0; i < 5; ++i) {
      const int j = physics.joint(names[i]);
      measured_[i] = j >= 0 ? d->qpos[m->jnt_qposadr[j]] : 0.0;
      velocity_[i] = j >= 0 ? d->qvel[m->jnt_dofadr[j]] : 0.0;
      const int a = physics.actuator(motors[i]);
      effort_[i] = a >= 0 ? d->actuator_force[a] : 0.0;
    }
  }
  // 쥐었나: 두 손가락이 다 닿은 물체. 상판에 실렸나: 몸통 (base_link) 위 8 cm 넘게 닿은 물체
  const int left = physics.body(name_prefix_ + "gripper_left_link"), right = physics.body(name_prefix_ + "gripper_right_link");
  const int base_link = physics.body(name_prefix_ + "base_link");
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

std::array<double, 3> OpenManipulatorX::tcp_world(const Physics* physics) const {
  if (physics == nullptr || physics->model() == nullptr) return {0.0, 0.0, 0.0};
  const auto p = physics->body_pose(physics->body(name_prefix_ + "end_effector_link"));
  return {p.x, p.y, p.z};
}

void OpenManipulatorX::start_at(const std::array<std::optional<double>, 5>& joints) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (!joints[i]) continue;
    manual_position_[i] = manual_target_[i] = controller_position_[i] = controller_target_[i] = measured_[i] = *joints[i];
    profiled_ = false;  // 다음 tick 에 잰 자리에서 다시 시작한다
  }
}

void OpenManipulatorX::release_all() {
  // 물리에서는 놓을 것이 없다 (쥔 것은 손가락 마찰로만 붙어 있다). 월드 물체를 지우기 전 표시만 지운다
  gripping_ = false;
}

void OpenManipulatorX::set_manual(bool manual) {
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

bool OpenManipulatorX::manual() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return manual_;
}

void OpenManipulatorX::set_target(const Joints& target) {
  std::lock_guard<std::mutex> lock(mutex_);
  manual_ = true;
  manual_target_ = target;
}

OpenManipulatorX::Joints OpenManipulatorX::target() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return manual_ ? manual_target_ : controller_target_;
}

void OpenManipulatorX::set_controller_target(const Joints& target) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (manual_) return;
  for (std::size_t i = 0; i < 5; ++i) {
    if (std::isfinite(target[i])) controller_target_[i] = target[i];  // NaN = 이 관절 명령 없음 (실기 OpenCR 과 같이 그대로)
  }
}

void OpenManipulatorX::set_torque(bool enabled) {
  std::lock_guard<std::mutex> lock(mutex_);
  torque_ = enabled;
}

mounts::ArmState OpenManipulatorX::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  mounts::ArmState state;
  state.position.assign(measured_.begin(), measured_.end());
  state.velocity.assign(velocity_.begin(), velocity_.end());
  state.effort.assign(effort_.begin(), effort_.end());
  state.gripping = gripping_.load();
  state.grip_force_limit = kGripForce;
  return state;
}

void OpenManipulatorX::add_joint_positions(std::map<std::string, double>& joints) const {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [name, value] : arm_joints(measured_)) joints[name] = value;  // 물리에서 잰 관절 (명령이 아니라 실제로 간 곳)
}

std::string OpenManipulatorX::blocked_by() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return blocked_by_;
}

void OpenManipulatorX::step_towards(Joints& position, const Joints& target, double dt) {
  for (std::size_t i = 0; i < position.size(); ++i) {
    const double max_step = (i == 4 ? kManualGripperSpeed : kManualJointSpeed) * dt;
    position[i] += std::clamp(target[i] - position[i], -max_step, max_step);
  }
}

void OpenManipulatorX::move(Joints& position, const Joints& next) {
  if (!collision_) {
    position = next;
    return;
  }
  // 이미 닿아 있던 쌍 (시작 자세 · 접은 자세) 은 허용하고, 새로 닿는 쌍이 생기는 자세로는 가지 않는다.
  // ponytail: 이미 닿은 쌍 안에서 더 파고드는 것은 못 막는다 (침투 깊이를 안 잰다).
  // 바닥은 물리가 실제 접촉으로 받친다 → 여기서는 자기 몸끼리만 (바닥을 막으면 손끝이 바닥 가까이에서 멈춰 누운 물체를 못 쥐었다)
  const auto self = [&](const Joints& q) {
    auto all = collision_->contacts(arm_joints(q));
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
  for (std::size_t i = 0; i < 5; ++i) steps = std::max(steps, static_cast<int>(std::ceil(std::abs(next[i] - position[i]) / (i == 4 ? 0.002 : 0.02))));
  bool blocked = false;
  const auto start = position;
  for (int k = 1; k <= steps; ++k) {
    Joints candidate{};
    for (std::size_t i = 0; i < 5; ++i) candidate[i] = start[i] + (next[i] - start[i]) * k / steps;
    if (free(candidate)) {
      position = candidate;
      continue;
    }
    // 막힌 관절만 멈추고 나머지는 계속 (실기에서도 닿은 서보만 걸린다)
    blocked = true;
    for (std::size_t i = 0; i < 5; ++i) {
      auto one = position;
      one[i] = candidate[i];
      if (one[i] != position[i] && free(one)) position = one;
    }
  }
  const std::string by = blocked ? to_string(blocking) : std::string{};
  if (by != blocked_by_ && !by.empty()) std::fprintf(stderr, "[open_manipulator_x] 팔 충돌로 멈춤: %s\n", by.c_str());
  blocked_by_ = by;
}

}  // namespace srf_simulator::robots::robotis
