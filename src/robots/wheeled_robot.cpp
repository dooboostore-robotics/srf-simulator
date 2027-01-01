#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_engine/util/i18n/error.hpp"
#include "srf_simulator/objects/urdf/urdf_object.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "srf_engine/math.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"

namespace srf_simulator::robots {

namespace i18n = srf_engine::i18n;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxSubstep = 0.05;
constexpr double kTwoPi = 2.0 * kPi;

double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

std::pair<double, double> wheel_speeds(const srf_engine::msgs::Twist& command, double wheel_radius, double separation) {
  const double half = separation / 2.0;
  return {(command.linear.x - command.angular.z * half) / wheel_radius,
          (command.linear.x + command.angular.z * half) / wheel_radius};
}

double quantize(double angle, int ticks_per_rev) {
  if (ticks_per_rev <= 0) {
    return angle;
  }
  const double step = kTwoPi / ticks_per_rev;
  return std::round(angle / step) * step;
}

std::string text_of(const std::string& path) {
  std::ifstream stream(path);
  std::stringstream text;
  text << stream.rdbuf();
  if (text.str().empty()) throw i18n::Error("srf-simulator.common.cannot_read_the_urdf_of", path.c_str());
  return text.str();
}

// 속도 모터: kv · (목표 − q̇), 힘 한계
void add_velocity_motor(mjSpec* spec, const char* name, const char* joint, double kv, double force) {
  mjsActuator* a = mjs_addActuator(spec, nullptr);
  mjs_setString(a->name, name);
  mjs_setString(a->target, joint);
  a->trntype = mjTRN_JOINT;
  a->gaintype = mjGAIN_FIXED;
  a->biastype = mjBIAS_AFFINE;
  a->gainprm[0] = kv;
  a->biasprm[0] = 0.0;
  a->biasprm[1] = 0.0;
  a->biasprm[2] = -kv;
  a->forcelimited = 1;
  a->forcerange[0] = -force;
  a->forcerange[1] = force;
}

}  // namespace

WheeledRobot::WheeledRobot(const RobotConfig& robot, bool noisy, std::optional<std::uint32_t> seed)
    : SimulatorRobot(robot), urdf_(srf_engine::parse_urdf(text_of(robot.object.urdf))), visualizer_(text_of(robot.object.urdf)), noisy_(noisy), rng_(seed ? *seed : std::random_device{}()) {
  radius = config_.body.radius;
  height = config_.body.height;
  movable = false;
  const auto joints = joints_of_links(config_.object.urdf);
  for (const auto& [link, joint] : {std::pair{&config_.left, &left_joint_}, std::pair{&config_.right, &right_joint_}}) {
    if (!config_.drive) continue;
    if (joints.count(*link) == 0) throw i18n::Error("srf-simulator.wheeled_robot.robots_drive_the_link_is", config_.name.c_str(), link->c_str());
    *joint = joints.at(*link);
  }
  if (config_.lidar) {  // 관절이 0 일 때 라이다의 자리
    srf_engine::msgs::Transform at;
    for (std::string link = config_.lidar->link; link != urdf_.root;) {
      const auto up = std::find_if(urdf_.joints.begin(), urdf_.joints.end(), [&](const auto& joint) { return joint.child == link; });
      if (up == urdf_.joints.end()) throw i18n::Error("srf-simulator.wheeled_robot.robots_lidar_the_urdf_has", config_.name.c_str(), link.c_str());
      at = srf_engine::math::compose({{up->xyz[0], up->xyz[1], up->xyz[2]}, srf_engine::math::from_rpy(up->rpy[0], up->rpy[1], up->rpy[2])}, at);
      link = up->parent;
    }
    lidar_mount_ = {at.translation.x, at.translation.y, at.translation.z};
  }
  const NoiseConfig& noise = config_.noise;
  left_slip_ = {noise.wheel_spread, 0.0, noise.left_wheel_scale}, right_slip_ = {noise.wheel_spread, 0.0, noise.right_wheel_scale};
  gyro_ = {noise.gyro_spread, noise.gyro_bias, 0.0}, accel_ = {noise.accel_spread, noise.accel_bias, 0.0}, lidar_range_ = {noise.lidar_spread, 0.0, 0.0};
  if (!robot.arm && !robot.legs) links_changed(robot.object.links, {});  // 팔이 있으면 ArmRobot 이 부른다
}

WheeledRobot::~WheeledRobot() {
  if (robot_spec_ != nullptr) mj_deleteSpec(robot_spec_);
}

// URDF 를 MuJoCo 몸으로 (월드 Physics 의 spec 에 붙인다). 충돌 형상 · 질량 · 관절 · 한계는 URDF 그대로. URDF 에 없는 값 (바퀴 모터 · 마찰 · 캐스터 · 무게 중심) 은 robot_ 에서
void WheeledRobot::attach_physics(Physics& physics) {
  attached_ = true;
  name_prefix_ = physics.claim_robot_prefix();  // 물리 이름 앞머리 — 이 월드의 첫 로봇은 "" (이름 그대로)
  if (name_prefix_.empty() && urdf_.root == "world") name_prefix_ = "robot/";  // 바닥에 고정된 로봇의 뿌리는 흔히 world 인데 (ROS), 물리 세상의 몸 이름도 world 다
  std::string error;
  robot_spec_ = read_urdf(config_.object.urdf, error, config_.object.packages);
  if (robot_spec_ == nullptr) {
    std::fputs(i18n::text("srf-simulator.wheeled_robot.robot_mujoco_cannot_read_the", config_.object.urdf.c_str(), error.c_str()).c_str(), stderr);
    return;
  }
  mjsBody* base = mjs_findBody(robot_spec_, urdf_.root.c_str());
  if (base == nullptr) {
    std::fputs(i18n::text("srf-simulator.wheeled_robot.robot_the_urdf_has_no", config_.object.urdf.c_str()).c_str(), stderr);
    return;
  }
  // 자유 관절에는 이름을 붙인다 — 다시 컴파일할 때 상태를 관절 이름으로 옮긴다 (이름이 없으면 원점으로 돌아가 겹쳐 튄다)
  if (config_.drive || config_.legs) mjs_setString(mjs_addFreeJoint(base)->name, (urdf_.root + "_free").c_str());
  if (mjsBody* trunk = mjs_findBody(robot_spec_, config_.body.link.c_str()); trunk != nullptr && config_.body.center_of_mass) std::copy_n(config_.body.center_of_mass->begin(), 3, trunk->ipos);
  for (mjsElement* e = mjs_firstElement(robot_spec_, mjOBJ_GEOM); e != nullptr; e = mjs_nextElement(robot_spec_, e)) {
    mjsGeom* g = mjs_asGeom(e);
    g->contype = kRobotContype;
    g->conaffinity = kRobotConaffinity;
    g->group = kRobotGroup;
    g->condim = 3;
    g->friction[0] = config_.body.friction;
  }
  const auto first_geom = [&](const char* link) -> mjsGeom* {
    mjsBody* b = mjs_findBody(robot_spec_, link);
    return b ? mjs_asGeom(mjs_firstChild(b, mjOBJ_GEOM, false)) : nullptr;
  };
  if (config_.drive) {
    for (const auto& wheel : {config_.left, config_.right})
      if (mjsGeom* g = first_geom(wheel.c_str())) g->friction[0] = config_.drive->tire_friction;
    for (const auto& [link, caster] : config_.drive->casters) {
      if (mjsGeom* g = first_geom(link.c_str())) {
        g->type = mjGEOM_SPHERE;
        g->size[0] = caster.radius;
        g->friction[0] = caster.friction;
        g->friction[1] = g->friction[2] = 0.0;
      }
    }
  }
  for (mjsElement* e = mjs_firstElement(robot_spec_, mjOBJ_JOINT); e != nullptr; e = mjs_nextElement(robot_spec_, e)) {
    mjsJoint* j = mjs_asJoint(e);
    if (j->type == mjJNT_FREE) continue;
    j->armature = config_.body.joint_armature;  // 감속기를 거친 모터 회전자 관성
    j->damping = config_.body.joint_damping;
    // URDF effort="1" 을 MuJoCo 는 관절 토크 한도로 읽는다 (1 N·m 이면 팔이 제 무게도 못 든다). 한도는 모터 (실물 값) 에만 둔다
    j->actfrclimited = mjLIMITED_FALSE;
  }
  if (config_.drive && config_.drive->tire) soften_wheels();
  prepare_body(robot_spec_);

  mjsFrame* frame = mjs_addFrame(physics.world_body(), nullptr);
  frame->pos[0] = pose.x;
  frame->pos[1] = pose.y;
  frame->quat[0] = std::cos(pose.theta / 2.0);
  frame->quat[3] = std::sin(pose.theta / 2.0);
  mjsBody* attached = mjs_attachBody(frame, base, name_prefix_.c_str(), "");
  if (attached == nullptr) {
    std::fputs(i18n::text("srf-simulator.wheeled_robot.robot_mujoco_cannot_attach_the", mjs_getError(physics.spec())).c_str(), stderr);
    return;
  }
  body = name_prefix_ + urdf_.root;  // 이 로봇의 뿌리 몸 (WorldObject::sync 가 자세를 읽는다)
  mjSpec* spec = physics.spec();
  if (config_.drive)
    for (const auto& [motor, joint] : {std::pair{"wheel_left", &left_joint_}, std::pair{"wheel_right", &right_joint_}})
      add_velocity_motor(spec, (name_prefix_ + motor).c_str(), (name_prefix_ + *joint).c_str(), config_.drive->motor.gain, config_.drive->motor.max_force);
  add_motors(spec);
  links_.attach(spec, attached, name_prefix_, robot_spec_->compiler.degree != 0);
  links_.apply(physics, config_.object.links);
  body_attached(physics);
  physics.changed();
}

// 타이어: 딱딱한 바퀴에 두른 고무 띠 (탄성 E, 두께 t, 너비 w). 깊이 δ 로 눌리면 닿은 길이는 2 √(2 r δ) 이고, 그 안의 고무가 저마다 눌린 만큼 민다:
//   무게 = E w / t · 4/3 · √(2 r) · δ^1.5  (깊을수록 단단하다)
// 구르는 반지름은 δ 의 1/3 만큼만 준다 (유효 반지름 ≈ r − δ/3: 닿는 면의 고무가 접혀 들어간다). 그래서 δ 의 2/3 는 바퀴 축과 몸 사이의 용수철이, 1/3 은 부딪히는 모양의 반지름이 맡는다
namespace {
constexpr double kHubShare = 2.0 / 3.0;
double tire_load(const DriveConfig& drive, const Tire& tire, double deflection) {
  return drive.tire->elasticity * 1e6 * tire.width / drive.tire->thickness * 4.0 / 3.0 * std::sqrt(2.0 * tire.radius) * std::pow(deflection, 1.5);
}
// 물리의 용수철은 곧은 것뿐이다: 걸음마다 지금 깊이에서 무게의 곡선에 닿는 직선으로 바꾼다 (δ^1.5 의 접선: 기울기 1.5 배, 0 이 되는 자리는 지금의 1/3).
// 무게 ÷ 깊이로 하면 한 걸음 늦은 값이 떨림을 키운다. 뜬 바퀴는 기울기가 0 이 되지 않게
struct Hub { double stiffness, rest; };
Hub hub_spring(const DriveConfig& drive, const Tire& tire) {
  const double at = std::max(tire.deflection, 1e-3 * tire.radius);
  return {1.5 * tire_load(drive, tire, at) / (kHubShare * at), kHubShare * at / 3.0};
}
double hub_damping(double stiffness) { return stiffness * 0.005; }                          // 고무의 감쇠. 어림: 5 ms 쯤 늦게 따라온다
double hub_armature(double stiffness, double step) { return 4.0 * stiffness * step * step; }  // 이보다 가벼우면 이 걸음에서 떤다 (재 본 것: 1 배면 몇 초를 떤다). 무게에는 안 든다
}  // namespace

void WheeledRobot::soften_wheels() {
  for (const auto& link : {config_.left, config_.right}) {
    mjsBody* wheel = mjs_findBody(robot_spec_, link.c_str());
    mjsJoint* turning = mjs_asJoint(mjs_firstChild(wheel, mjOBJ_JOINT, false));
    mjsGeom* round = mjs_asGeom(mjs_firstChild(wheel, mjOBJ_GEOM, false));
    if (round == nullptr || round->type != mjGEOM_CYLINDER) throw i18n::Error("srf-simulator.wheeled_robot.a_tire_needs_a_cylinder", config_.name.c_str(), link.c_str());
    mjs_setString(round->name, (link + "_tire").c_str());
    Tire& tire = tires_[link];
    tire = {}, tire.radius = round->size[0], tire.width = 2.0 * round->size[1], tire.deflection = 0.02 * tire.radius;
    std::copy_n(turning->axis, 3, tire.axis.begin());
    const auto [stiffness, rest] = hub_spring(*config_.drive, tire);
    // 관절은 앞의 것부터 듣는다: 눌림 (몸의 위아래) 이 먼저고 그 다음에 돈다. 그래서 도는 관절을 뒤에 다시 붙인다
    const mjsJoint was = *turning;
    const std::string name = mjs_getString(turning->name);
    mjs_delete(turning->element);
    mjsJoint* press = mjs_addJoint(wheel, nullptr);
    mjs_setString(press->name, (link + "_press").c_str());
    press->type = mjJNT_SLIDE;
    const mjtNum up[3] = {0.0, 0.0, 1.0};
    mjtNum back[4];
    mju_negQuat(back, wheel->quat), mju_rotVecQuat(press->axis, up, back);
    press->stiffness = stiffness, press->springref = rest, press->damping = hub_damping(stiffness), press->armature = hub_armature(stiffness, world->physics()->spec()->option.timestep);
    press->limited = mjLIMITED_TRUE, press->range[0] = -tire.radius, press->range[1] = kHubShare * std::min(config_.drive->tire->thickness, 0.5 * tire.radius);  // 고무가 다 눌리면 딱딱한 바퀴가 닿는다
    mjsJoint* again = mjs_addJoint(wheel, nullptr);
    const mjsJoint fresh = *again;
    *again = was;
    again->element = fresh.element, again->name = fresh.name, again->userdata = fresh.userdata, again->info = fresh.info;
    mjs_setString(again->name, name.c_str());
  }
}

void WheeledRobot::squeeze_wheels(Physics& physics, double dt) {
  for (auto& [link, tire] : tires()) {
    const double press = std::max(0.0, physics.spring(name_prefix_ + link + "_press").value_or(0.0));
    Tire now = tire;
    now.deflection = press / kHubShare;
    now.load = tire_load(*config_.drive, now, now.deflection);
    now.pressure = now.deflection > 0.0 ? now.load / (now.width * 2.0 * std::sqrt(2.0 * now.radius * now.deflection)) : 0.0;
    const auto [stiffness, rest] = hub_spring(*config_.drive, now);
    physics.set_spring(name_prefix_ + link + "_press", stiffness, rest, hub_damping(stiffness), hub_armature(stiffness, physics.spec()->option.timestep));
    now.shrunk += (now.deflection - press - now.shrunk) * std::min(1.0, dt / 0.05);  // 천천히: 바로 따라가면 몸을 흔든다
    physics.shrink_geom(name_prefix_ + link + "_tire", now.shrunk);
    std::lock_guard<std::mutex> lock(state_mutex_);
    tires_.at(link) = now;
  }
}

std::map<std::string, Tire> WheeledRobot::tires() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return tires_;
}

// 물리 한 step 뒤: 몸 자세 · 바퀴 엔코더 · 몸의 실제 속도 (IMU)
void WheeledRobot::sync(const Physics& physics) {
  WorldObject::sync(physics);
  const mjModel* m = physics.model();
  const mjData* d = physics.data();
  if (m == nullptr) return;
  const auto joint = [&](const std::string& name, bool velocity) {
    if (name.empty()) return 0.0;
    const int j = physics.joint(name_prefix_ + name);
    return j < 0 ? 0.0 : velocity ? d->qvel[m->jnt_dofadr[j]] : d->qpos[m->jnt_qposadr[j]];
  };
  std::lock_guard<std::mutex> lock(state_mutex_);
  left_position_ = joint(left_joint_, false);
  right_position_ = joint(right_joint_, false);
  left_velocity_ = joint(left_joint_, true);
  right_velocity_ = joint(right_joint_, true);
  if (const double delay = status_delay_; delay > 0.0) wheel_line_.push(now_, {left_position_, right_position_, left_velocity_, right_velocity_}, delay);
  else wheel_line_.clear();
  // 자유 관절 속도 — 선속도는 월드, 각속도는 몸 기준
  const int root = physics.body(name_prefix_ + urdf_.root);
  if (const int j = root >= 0 ? m->body_jntadr[root] : -1; j >= 0) {
    const mjtNum* v = d->qvel + m->jnt_dofadr[j];
    last_linear_velocity_ = v[0] * std::cos(pose.theta) + v[1] * std::sin(pose.theta);
    last_angular_velocity_ = v[5];
  }
}

void WheeledRobot::set_command(const srf_engine::msgs::Twist& command) {
  later([this, command] {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_ = command;
  });
}

void WheeledRobot::later(std::function<void()> command) {
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (const double delay = command_delay_; delay > 0.0 || !commands_.empty()) {
      commands_.emplace_back(now_ + delay, std::move(command));
      return;
    }
  }
  command();
}

bool WheeledRobot::apply(const RobotConfig& next) {
  if (!next.same_build(config_)) throw i18n::Error("srf-simulator.wheeled_robot.robots_drive_arm_and_sensors", next.name.c_str());
  if (next.physics.current_ratio && !config_.arm && !config_.legs) throw i18n::Error("srf-simulator.wheeled_robot.robots_current_ratio_has_no", next.name.c_str(), kind().c_str());
  bool rebuild = false;
  const LinkConfigs &links = next.object.links, before = config_.object.links;
  if (next.object.urdf == config_.object.urdf && !(links == before)) {
    if (attached_) links_.check(links);
    links_changed(links, before);
    if (attached_) rebuild = links_.apply(*world->physics(), links);
  }
  take(next);
  left_ratio_ = next.physics.left_speed_ratio.value_or(1.0), right_ratio_ = next.physics.right_speed_ratio.value_or(1.0), current_ratio_ = next.physics.current_ratio.value_or(1.0);
  command_delay_ = next.physics.command_delay.value_or(0.0), status_delay_ = next.physics.status_delay.value_or(0.0);
  return rebuild;
}

void WheeledRobot::links_changed(const LinkConfigs& now, const LinkConfigs& /*before*/) {
  for (const auto& [name, link] : now) if (link.encoder_offset) throw i18n::Error("srf-simulator.wheeled_robot.only_joints_of_the_arm", name.c_str());
}

srf_engine::msgs::Twist WheeledRobot::command() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return command_;
}

RobotState WheeledRobot::state() const {
  RobotState result;
  result.command = command();
  result.joints = joint_positions();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    result.scan_ranges = truth_scan_ranges_;
    result.scan_pose = truth_scan_pose_;
  }

  result.visuals = visualizer_.visuals(pose, result.joints);
  return result;
}

void WheeledRobot::tick(double time, double dt) {
  if (dt <= 0.0) {
    return;
  }
  for (;;) {  // 앞 걸음까지 닿은 명령
    std::function<void()> arrived;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      now_ = time;
      if (commands_.empty() || commands_.front().first > time - dt + 1e-6) break;
      arrived = std::move(commands_.front().second);
      commands_.pop_front();
    }
    arrived();
  }
  srf_engine::msgs::Twist command;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command = command_;
  }
  const auto [left_wanted, right_wanted] = config_.drive ? wheel_speeds(command, config_.drive->wheel_radius, config_.drive->wheel_separation) : std::pair{0.0, 0.0};  // 제어기가 믿는 크기로 푼다
  const double most = config_.drive && config_.drive->motor.max_speed > 0.0 ? config_.drive->motor.max_speed : INFINITY;
  const double left_target = std::clamp(left_wanted * left_ratio_, -most, most), right_target = std::clamp(right_wanted * right_ratio_, -most, most);

  Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (physics != nullptr) {
    // 물리 월드: 바퀴 속도 모터에 목표를 준다 (실제로 얼마나 굴렀나 · 미끄러졌나는 물리가 정한다 — 엔코더 · 속도는 sync)
    if (!attached_) attach_physics(*physics);
    if (physics->model() != nullptr) {
      if (held_at_) place_held(*physics);
      squeeze_wheels(*physics, dt);
      for (const auto& [motor, target] : {std::pair{"wheel_left", left_target}, std::pair{"wheel_right", right_target}}) {
        physics->enable_actuator(name_prefix_ + motor, wheel_torque_.load());
        if (const int id = physics->actuator(name_prefix_ + motor); id >= 0) physics->data()->ctrl[id] = target;
      }
    }
  } else if (config_.drive) {
    move_kinematic(dt, wheel_torque_.load() ? left_target : 0.0, wheel_torque_.load() ? right_target : 0.0);
  }
  tick_parts(physics, time, dt);

  imu_accum_ += dt;
  if (config_.imu && imu_accum_ + 1e-12 >= config_.imu->period) {
    const double imu_dt = imu_accum_;
    imu_accum_ = 0.0;
    sample_imu(time, imu_dt);
  }
  scan_accum_ += dt;
  if (config_.lidar && scan_accum_ + 1e-12 >= config_.lidar->period) {
    scan_accum_ = 0.0;
    sample_scan(time);
  }
  camera_clock_.step(time, dt);  // 카메라 시뮬이 이 시각의 장면을 찍는다 (잠금 밖 — 콜백이 관절값을 읽는다)
}

// 물리 없는 월드: 차동 구동 기구학 (바퀴 목표 속도 그대로 + noisy 면 미끄러짐 · 엔코더 칸)
void WheeledRobot::move_kinematic(double dt, double left_target, double right_target) {
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    left_velocity_ = left_target;
    right_velocity_ = right_target;
    left_angle_ += left_velocity_ * dt;
    right_angle_ += right_velocity_ * dt;
    left_position_ = noisy_ ? quantize(left_angle_, static_cast<int>(config_.noise.encoder_ticks)) : left_angle_;
    right_position_ = noisy_ ? quantize(right_angle_, static_cast<int>(config_.noise.encoder_ticks)) : right_angle_;
  }

  // 정지 중에는 바퀴 슬립 잡음을 넣지 않는다. 실제 바퀴도 구동하지 않으면
  // 제자리에서 랜덤하게 굴러가지 않는다.
  const double contact_left =
      noisy_ && std::abs(left_velocity_) > 1e-6 ? left_slip_.apply(left_velocity_, rng_)
                                                : left_velocity_;
  const double contact_right =
      noisy_ && std::abs(right_velocity_) > 1e-6 ? right_slip_.apply(right_velocity_, rng_)
                                                 : right_velocity_;
  const double linear = config_.drive->wheel_radius * (contact_left + contact_right) / 2.0;
  const double angular = config_.drive->wheel_radius * (contact_right - contact_left) / config_.drive->wheel_separation;
  apply_motion(dt, linear, angular);
}

void WheeledRobot::apply_motion(double dt, double linear, double angular) {
  const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(linear) * dt / kMaxSubstep)));
  const double h = dt / static_cast<double>(steps);
  for (int i = 0; i < steps; ++i) {
    const double middle = pose.theta + angular * h / 2.0;
    double x = pose.x + linear * std::cos(middle) * h;
    double y = pose.y + linear * std::sin(middle) * h;
    if (world != nullptr) {
      const auto [px, py] = world->push_out(x, y, radius);
      x = px;
      y = py;
    }
    pose.x = x;
    pose.y = y;
    pose.theta = wrap(pose.theta + angular * h);
  }
  last_linear_velocity_ = linear;
  last_angular_velocity_ = angular;
}

std::array<double, 2> WheeledRobot::base_tilt() const {
  const auto rpy = srf_engine::math::to_rpy({orientation[1], orientation[2], orientation[3], orientation[0]});
  return {rpy.roll, rpy.pitch};
}

void WheeledRobot::move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) {
  SimulatorRobot::move_to(new_pose, new_z);
  if (held_at_) held_at_->x = new_pose.x, held_at_->y = new_pose.y, held_at_->yaw = new_pose.theta;
  orientation = {std::cos(new_pose.theta / 2.0), 0.0, 0.0, std::sin(new_pose.theta / 2.0)};
  if (Physics* physics = world != nullptr ? world->physics() : nullptr; physics != nullptr && attached_) physics->place(body, {new_pose.x, new_pose.y, new_z, orientation});
}

void WheeledRobot::place_held(Physics& physics) {
  const auto q = srf_engine::math::from_rpy(held_at_->roll, held_at_->pitch, held_at_->yaw);
  Pose3D at{held_at_->x, held_at_->y, 0.0, {q.w, q.x, q.y, q.z}};
  physics.place(body, at);
  const mjModel* m = physics.model();
  const mjData* d = physics.data();
  const int root = physics.body(body);
  double lowest = std::numeric_limits<double>::infinity();  // 부딪히는 형상의 가장 낮은 곳
  for (int g = 0; g < m->ngeom; ++g) {
    if (m->body_rootid[m->geom_bodyid[g]] != root || m->geom_contype[g] == 0) continue;
    const mjtNum *up = d->geom_xmat + 9 * g + 6, *size = m->geom_size + 3 * g, *box = m->geom_aabb + 6 * g;  // up = 형상 좌표로 본 위쪽
    double low = d->geom_xpos[3 * g + 2];
    if (m->geom_type[g] == mjGEOM_SPHERE) low -= size[0];
    else if (m->geom_type[g] == mjGEOM_CYLINDER || m->geom_type[g] == mjGEOM_ELLIPSOID)  // 둥글린 바퀴 (shape: ellipsoid) 도 기울이면 타이어의 모서리로 딛는다
      low -= std::abs(up[2]) * size[m->geom_type[g] == mjGEOM_CYLINDER ? 1 : 2] + std::sqrt(std::max(0.0, 1.0 - up[2] * up[2])) * size[0];
    else for (int k = 0; k < 3; ++k) low += up[k] * box[k] - std::abs(up[k]) * box[3 + k];  // 상자는 꼭 맞고, 메시는 그 상자로
    lowest = std::min(lowest, low);
  }
  if (std::isfinite(lowest)) at.z = held_at_->z - lowest, physics.place(body, at);
}

srf_engine::msgs::Pose2D WheeledRobot::scan_pose() const {
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  return {pose.x + c * lidar_mount_[0] - s * lidar_mount_[1], pose.y + s * lidar_mount_[0] + c * lidar_mount_[1], pose.theta};
}

std::map<std::string, double> WheeledRobot::joint_positions() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!config_.drive) return {};
  return {{left_joint_, left_position_}, {right_joint_, right_position_}};
}

double WheeledRobot::wheel(std::size_t i) const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (wheel_line_.empty()) return std::array{left_position_, right_position_, left_velocity_, right_velocity_}[i];
  return wheel_line_.read(now_ - status_delay_, [](const auto& a, const auto& b, double mix) {
    auto out = a;
    for (std::size_t k = 0; k < out.size(); ++k) out[k] = a[k] * (1.0 - mix) + b[k] * mix;
    return out;
  })[i];
}
double WheeledRobot::left_position() const { return wheel(0); }
double WheeledRobot::right_position() const { return wheel(1); }
double WheeledRobot::left_velocity() const { return wheel(2); }
double WheeledRobot::right_velocity() const { return wheel(3); }

void WheeledRobot::set_scan_callback(std::function<void(const srf_engine::msgs::LaserScan&)> callback) {
  scan_callback_ = std::move(callback);
}

void WheeledRobot::set_imu_callback(std::function<void(const srf_engine::msgs::Imu&)> callback) {
  imu_callback_ = std::move(callback);
}

void WheeledRobot::sample_scan(double time) {
  const LidarConfig& lidar = *config_.lidar;
  const int beams = static_cast<int>(lidar.beams);
  const double inc = kTwoPi / beams;
  double sensor_x = scan_pose().x, sensor_y = scan_pose().y;
  double sensor_z = lidar_mount_[2];
  std::vector<float> hits;
  if (const auto* physics = world != nullptr ? world->physics() : nullptr; physics != nullptr && physics->model() != nullptr && attached_) {
    const int mount = physics->body(name_prefix_ + lidar.link);
    const auto p = physics->body_pose(mount);  // 실제 라이다 자리 (몸이 기울면 같이)
    sensor_x = p.x;
    sensor_y = p.y;
    sensor_z = p.z;
    for (int i = 0; i < beams; ++i) {  // 광선도 라이다의 면 위에 있다: 기울면 바닥이 보인다
      const auto dir = srf_engine::math::rotate({p.q[1], p.q[2], p.q[3], p.q[0]}, {std::cos(i * inc), std::sin(i * inc), 0.0});
      hits.push_back(static_cast<float>(physics->ray({p.x, p.y, p.z}, {dir.x, dir.y, dir.z}, {1, 1, 0, 0, 0, 0}, mount)));  // 환경 · 다른 로봇 · 제 몸 (라이다의 통만 빼고)
    }
  }
  if (hits.empty() && world != nullptr) {
    std::vector<double> angles(static_cast<std::size_t>(beams));
    for (int i = 0; i < beams; ++i) angles[static_cast<std::size_t>(i)] = pose.theta + static_cast<double>(i) * inc;
    world->ray_distances(sensor_x, sensor_y, angles, sensor_z, hits);
  }
  hits.resize(static_cast<std::size_t>(beams), std::numeric_limits<float>::infinity());
  std::vector<float> truth = hits;
  for (auto& range : truth) {
    if (!(static_cast<double>(range) >= lidar.min_range && static_cast<double>(range) <= lidar.max_range)) {
      range = std::numeric_limits<float>::infinity();
    }
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    truth_scan_ranges_ = std::move(truth);
    truth_scan_pose_ = {sensor_x, sensor_y, pose.theta};
  }
  for (auto& range : hits) {
    const double distance = static_cast<double>(range);
    if (!(distance >= lidar.min_range && distance <= lidar.max_range)) {
      range = std::numeric_limits<float>::infinity();
    } else if (noisy_) {
      std::uniform_real_distribution<double> uniform(0.0, 1.0);
      if (uniform(rng_) < config_.noise.lidar_dropout) {
        range = std::numeric_limits<float>::infinity();
      } else {
        range = static_cast<float>(lidar_range_.apply(distance, rng_));
      }
    }
  }
  srf_engine::msgs::LaserScan scan;
  scan.header.stamp = time;
  scan.header.frame_id = lidar.link;
  scan.angle_min = 0.0;
  scan.angle_max = kTwoPi - inc;
  scan.angle_increment = inc;
  scan.range_min = lidar.min_range;
  scan.range_max = lidar.max_range;
  scan.ranges = std::move(hits);
  if (scan_callback_) {
    scan_callback_(scan);
  }
}

void WheeledRobot::sample_imu(double time, double imu_dt) {
  const double true_linear = last_linear_velocity_;
  const double true_angular = last_angular_velocity_;

  double measured_angular = true_angular;
  if (noisy_) {
    std::normal_distribution<double> walk(0.0, 1.0);
    bias_walk_ += walk(rng_) * config_.noise.gyro_walk * std::sqrt(imu_dt);
    measured_angular = gyro_.apply(true_angular, rng_) + bias_walk_;
  }
  const auto body_now = attached_ ? srf_engine::msgs::Quaternion{orientation[1], orientation[2], orientation[3], orientation[0]} : srf_engine::math::from_yaw(pose.theta);
  const auto turned = srf_engine::math::multiply(srf_engine::math::conjugate(last_imu_orientation_), body_now);  // 앞에 잰 때부터 (몸 기준)
  last_imu_orientation_ = body_now;
  const double rate = imu_dt > 0.0 ? std::copysign(2.0, turned.w) / imu_dt : 0.0;
  if (held_at_) measured_angular += turned.z * rate - true_angular;  // 손이 돌린다
  yaw_error_ += (measured_angular - (held_at_ ? turned.z * rate : true_angular)) * imu_dt;
  integrated_time_ += imu_dt;

  const double forward_accel = imu_dt > 0.0 ? (true_linear - last_imu_linear_velocity_) / imu_dt : 0.0;
  const double lateral_accel = true_linear * true_angular;
  last_imu_linear_velocity_ = true_linear;
  const double measured_forward_accel = noisy_ ? accel_.apply(forward_accel, rng_) : forward_accel;
  const double measured_lateral_accel = noisy_ ? accel_.apply(lateral_accel, rng_) : lateral_accel;
  const auto up = srf_engine::math::rotate(srf_engine::math::conjugate(body_now), {0.0, 0.0, world != nullptr ? world->gravity() : 9.81});  // 가만히 있는 가속도계가 재는 위쪽

  srf_engine::msgs::Imu imu;
  imu.header.stamp = time;
  imu.header.frame_id = config_.imu->link;
  imu.orientation = srf_engine::math::multiply(srf_engine::math::from_yaw(yaw_error_), body_now);
  imu.angular_velocity = {turned.x * rate, turned.y * rate, measured_angular};
  imu.linear_acceleration = {up.x + measured_forward_accel, up.y + measured_lateral_accel, noisy_ ? accel_.apply(up.z, rng_) : up.z};
  if (noisy_) {
    const double yaw_sigma = std::abs(gyro_.bias) * integrated_time_ + gyro_.sigma * std::sqrt(integrated_time_);
    imu.orientation_covariance[8] = yaw_sigma * yaw_sigma;
    const double gyro_variance = gyro_.variance();
    imu.angular_velocity_covariance[0] = gyro_variance;
    imu.angular_velocity_covariance[4] = gyro_variance;
    imu.angular_velocity_covariance[8] = gyro_variance;
    const double accel_variance = accel_.variance();
    imu.linear_acceleration_covariance[0] = accel_variance;
    imu.linear_acceleration_covariance[4] = accel_variance;
    imu.linear_acceleration_covariance[8] = accel_variance;
  }
  if (imu_callback_) {
    imu_callback_(imu);
  }
}

}  // namespace srf_simulator::robots
