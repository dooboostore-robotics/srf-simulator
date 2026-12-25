#include "srf_simulator/robots/robotis/turtlebot3_waffle_pi/turtlebot3_waffle_pi.hpp"
#include "srf_simulator/objects/urdf/urdf_object.hpp"
#include "srf_simulator/roughness.hpp"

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
#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"

namespace srf_simulator::robots::robotis {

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

RobotVisual box_visual(const srf_engine::msgs::Transform& transform, std::array<double, 3> size,
                       std::array<double, 3> color) {
  RobotVisual visual;
  visual.type = RobotVisualType::Box;
  visual.transform = transform;
  visual.size = size;
  visual.color = color;
  visual.roughness = roughness::kPlastic;
  return visual;
}

RobotVisual cylinder_visual(const srf_engine::msgs::Transform& transform, double radius, double length,
                            int sides, std::array<double, 3> color, double rough = roughness::kPlastic) {
  RobotVisual visual;
  visual.type = RobotVisualType::Cylinder;
  visual.transform = transform;
  visual.radius = radius;
  visual.length = length;
  visual.sides = sides;
  visual.color = color;
  visual.roughness = rough;
  return visual;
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

TurtleBot3WafflePi::TurtleBot3WafflePi(bool noisy, std::optional<std::uint32_t> seed, std::string urdf_path)
    : urdf_path_(std::move(urdf_path)), noisy_(noisy), rng_(seed ? *seed : std::random_device{}()) {
  radius = kBodyRadius;
  height = kBodyHeight;
  mass = 1.8;
  friction = 0.3;
  movable = false;
}

TurtleBot3WafflePi::~TurtleBot3WafflePi() {
  if (robot_spec_ != nullptr) mj_deleteSpec(robot_spec_);
}

std::string TurtleBot3WafflePi::default_urdf() { return robots_directory() + "/robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf"; }

// URDF 를 MuJoCo 몸으로 (월드 Physics 의 spec 에 붙인다). 충돌 형상 · 질량 · 관절 · 한계는 URDF 그대로. URDF 에 없는 실물 값만 여기서 넣는다:
//   - 바퀴: 속도 모터 (Dynamixel XM430-W210, 정지 토크 3.0 N·m), 고무 마찰
//   - 볼 캐스터 2개: 구, 마찰 거의 없음 (URDF 는 작은 상자)
//   - base_link 무게 중심: URDF 는 바퀴 축 (0,0,0) 으로 적혀 있어 앞으로 넘어진다 → 몸체 상자 가운데 (-0.064, 0, 0.047)
void TurtleBot3WafflePi::attach_physics(Physics& physics) {
  attached_ = true;
  name_prefix_ = physics.claim_robot_prefix();  // 물리 이름 앞머리 — 이 월드의 첫 로봇은 "" (이름 그대로)
  std::string error;
  robot_spec_ = read_urdf(urdf_path_, error);
  if (robot_spec_ == nullptr) {
    std::fprintf(stderr, "[turtlebot3] MuJoCo URDF 파싱 실패 (%s): %s\n", urdf_path_.c_str(), error.c_str());
    return;
  }
  mjsBody* base = mjs_findBody(robot_spec_, "base_footprint");
  if (base == nullptr) {
    std::fprintf(stderr, "[turtlebot3] URDF 에 base_footprint 가 없다: %s\n", urdf_path_.c_str());
    return;
  }
  // 자유 관절에는 이름을 붙인다 — 다시 컴파일할 때 상태를 관절 이름으로 옮긴다 (이름이 없으면 원점으로 돌아가 겹쳐 튄다)
  mjs_setString(mjs_addFreeJoint(base)->name, "base_footprint_free");
  // drive 의 바퀴: 그 link 를 돌리는 관절에 모터를 단다
  for (const auto& [link, joint] : {std::pair{&left_link_, &left_joint_}, std::pair{&right_link_, &right_joint_}}) {
    mjsBody* wheel = mjs_findBody(robot_spec_, link->c_str());
    mjsElement* e = wheel != nullptr ? mjs_firstChild(wheel, mjOBJ_JOINT, false) : nullptr;
    if (e != nullptr && mjs_asJoint(e)->type == mjJNT_HINGE) *joint = mjs_getString(mjs_asJoint(e)->name);
    else if (!robot_.object.empty()) throw std::runtime_error("robots." + robot_.name + ".drive: 도는 관절로 붙은 link 가 아니다: " + *link);
  }
  if (mjsBody* base_link = mjs_findBody(robot_spec_, "base_link")) {
    base_link->ipos[0] = -0.064;
    base_link->ipos[1] = 0.0;
    base_link->ipos[2] = 0.047;
  }
  for (mjsElement* e = mjs_firstElement(robot_spec_, mjOBJ_GEOM); e != nullptr; e = mjs_nextElement(robot_spec_, e)) {
    mjsGeom* g = mjs_asGeom(e);
    g->contype = kRobotContype;
    g->conaffinity = kRobotConaffinity;
    g->group = kRobotGroup;
    g->condim = 3;
    g->friction[0] = 0.6;
  }
  const auto first_geom = [&](const char* link) -> mjsGeom* {
    mjsBody* b = mjs_findBody(robot_spec_, link);
    return b ? mjs_asGeom(mjs_firstChild(b, mjOBJ_GEOM, false)) : nullptr;
  };
  for (const auto& wheel : {left_link_, right_link_}) {
    if (mjsGeom* g = first_geom(wheel.c_str())) g->friction[0] = 1.0;  // 고무 바퀴 · 카펫
  }
  for (const char* caster : {"caster_back_right_link", "caster_back_left_link"}) {
    if (mjsGeom* g = first_geom(caster)) {
      g->type = mjGEOM_SPHERE;
      g->size[0] = 0.0049;  // 캐스터 링크 아래 끝이 바닥에 닿는다 (URDF 상자 아래면과 같다)
      g->friction[0] = 0.001;
      g->friction[1] = g->friction[2] = 0.0;
    }
  }
  for (mjsElement* e = mjs_firstElement(robot_spec_, mjOBJ_JOINT); e != nullptr; e = mjs_nextElement(robot_spec_, e)) {
    mjsJoint* j = mjs_asJoint(e);
    if (j->type == mjJNT_FREE) continue;
    j->armature = 0.01;  // 감속기를 거친 모터 회전자 관성
    j->damping = 0.05;
    // URDF effort="1" 을 MuJoCo 는 관절 토크 한도로 읽는다 (1 N·m 이면 팔이 제 무게도 못 든다). 한도는 모터 (실물 값) 에만 둔다
    j->actfrclimited = mjLIMITED_FALSE;
  }
  prepare_body(robot_spec_);

  mjsFrame* frame = mjs_addFrame(physics.world_body(), nullptr);
  frame->pos[0] = pose.x;
  frame->pos[1] = pose.y;
  frame->quat[0] = std::cos(pose.theta / 2.0);
  frame->quat[3] = std::sin(pose.theta / 2.0);
  mjsBody* attached = mjs_attachBody(frame, base, name_prefix_.c_str(), "");
  if (attached == nullptr) {
    std::fprintf(stderr, "[turtlebot3] MuJoCo: 로봇을 붙이지 못했다: %s\n", mjs_getError(physics.spec()));
    return;
  }
  body = name_prefix_ + "base_footprint";  // 이 로봇의 뿌리 몸 (WorldObject::sync 가 자세를 읽는다)
  radius = kPhysicsBodyRadius;
  mjSpec* spec = physics.spec();
  add_velocity_motor(spec, (name_prefix_ + "wheel_left").c_str(), (name_prefix_ + left_joint_).c_str(), 2.0, kWheelStallTorque);
  add_velocity_motor(spec, (name_prefix_ + "wheel_right").c_str(), (name_prefix_ + right_joint_).c_str(), 2.0, kWheelStallTorque);
  add_motors(spec);
  links_.attach(spec, attached, name_prefix_, robot_spec_->compiler.degree != 0);
  links_.apply(physics, config_.links);
  body_attached(physics);
  physics.changed();
}

// 물리 한 step 뒤: 몸 자세 · 바퀴 엔코더 · 몸의 실제 속도 (IMU)
void TurtleBot3WafflePi::sync(const Physics& physics) {
  WorldObject::sync(physics);
  const mjModel* m = physics.model();
  const mjData* d = physics.data();
  if (m == nullptr) return;
  const auto joint = [&](const std::string& name, bool velocity) {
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
  const int root = physics.body(name_prefix_ + "base_footprint");
  if (const int j = root >= 0 ? m->body_jntadr[root] : -1; j >= 0) {
    const mjtNum* v = d->qvel + m->jnt_dofadr[j];
    last_linear_velocity_ = v[0] * std::cos(pose.theta) + v[1] * std::sin(pose.theta);
    last_angular_velocity_ = v[5];
  }
}

void TurtleBot3WafflePi::set_command(const srf_engine::msgs::Twist& command) {
  later([this, command] {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_ = command;
  });
}

void TurtleBot3WafflePi::later(std::function<void()> command) {
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (const double delay = command_delay_; delay > 0.0 || !commands_.empty()) {
      commands_.emplace_back(now_ + delay, std::move(command));
      return;
    }
  }
  command();
}

bool TurtleBot3WafflePi::apply(const ObjectConfig& next) {
  bool rebuild = false;
  if (next.urdf == config_.urdf && !(next.links == config_.links)) {
    if (attached_) links_.check(next.links);
    links_changed(next.links, config_.links);
    if (attached_) rebuild = links_.apply(*world->physics(), next.links);
    config_.links = next.links;
  }
  SimulatorRobot::apply(next);
  return rebuild;
}

void TurtleBot3WafflePi::apply(const RobotConfig& next) {
  if (attached_ && (next.left != robot_.left || next.right != robot_.right)) throw std::runtime_error("robots." + next.name + ".drive: 도는 중에 바퀴의 link 를 바꿀 수 없다");
  if (next.physics.current_ratio && dynamic_cast<const mounts::ArmMount*>(this) == nullptr) throw std::runtime_error("robots." + next.name + ".current_ratio: " + kind() + " 에는 팔이 없다");
  robot_ = next;
  if (!next.left.empty()) left_link_ = next.left;
  if (!next.right.empty()) right_link_ = next.right;
  left_ratio_ = next.physics.left_speed_ratio.value_or(1.0), right_ratio_ = next.physics.right_speed_ratio.value_or(1.0), current_ratio_ = next.physics.current_ratio.value_or(1.0);
  command_delay_ = next.physics.command_delay.value_or(0.0), status_delay_ = next.physics.status_delay.value_or(0.0);
}

void TurtleBot3WafflePi::links_changed(const LinkConfigs& now, const LinkConfigs& /*before*/) {
  for (const auto& [name, link] : now) if (link.encoder_offset) throw std::runtime_error(name + ": joint.encoder.offset 은 팔의 관절에만 있다");
}

srf_engine::msgs::Twist TurtleBot3WafflePi::command() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return command_;
}

RobotState TurtleBot3WafflePi::state() const {
  RobotState result;
  result.command = command();
  result.joints = joint_positions();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    result.scan_ranges = truth_scan_ranges_;
    result.scan_pose = truth_scan_pose_;
  }

  const srf_engine::msgs::Transform base{{pose.x, pose.y, 0.0}, srf_engine::math::from_yaw(pose.theta)};
  const auto local = [&](double x, double y, double z, const srf_engine::msgs::Quaternion& rotation = {}) {
    return srf_engine::math::compose(base, {{x, y, z}, rotation});
  };
  result.visuals.push_back(
      box_visual(local(0.0, 0.0, 0.057), {0.266, 0.266, 0.094}, {0.765, 0.792, 0.847}));
  result.visuals.push_back(
      box_visual(local(0.073, -0.011, 0.084), {0.04, 0.03, 0.03}, {0.216, 0.227, 0.259}));
  result.visuals.push_back(
      cylinder_visual(local(-0.064, 0.0, 0.132), 0.035, 0.03, 16, {0.255, 0.267, 0.306}));
  const srf_engine::msgs::Quaternion wheel_rotation = srf_engine::math::from_rpy(kPi / 2.0, 0.0, 0.0);
  for (double side : {-1.0, 1.0}) {
    result.visuals.push_back(cylinder_visual(local(0.0, side * 0.144, 0.023, wheel_rotation),
                                             0.033, 0.018, 16, {0.176, 0.184, 0.212}, roughness::kRubber));
    result.visuals.push_back(box_visual(local(-0.177, side * 0.064, 0.01),
                                        {0.03, 0.009, 0.02}, {0.353, 0.369, 0.408}));
  }
  return result;
}

void TurtleBot3WafflePi::tick(double time, double dt) {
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
  const auto [left_wanted, right_wanted] = wheel_speeds(command, kWheelRadius, kWheelSeparation);  // 제어기가 믿는 크기로 푼다
  const double left_target = left_wanted * left_ratio_, right_target = right_wanted * right_ratio_;

  Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (physics != nullptr) {
    // 물리 월드: 바퀴 속도 모터에 목표를 준다 (실제로 얼마나 굴렀나 · 미끄러졌나는 물리가 정한다 — 엔코더 · 속도는 sync)
    if (!attached_) attach_physics(*physics);
    if (physics->model() != nullptr) {
      for (const auto& [motor, target] : {std::pair{"wheel_left", left_target}, std::pair{"wheel_right", right_target}}) {
        physics->enable_actuator(name_prefix_ + motor, wheel_torque_.load());
        if (const int id = physics->actuator(name_prefix_ + motor); id >= 0) physics->data()->ctrl[id] = target;
      }
    }
  } else {
    move_kinematic(dt, wheel_torque_.load() ? left_target : 0.0, wheel_torque_.load() ? right_target : 0.0);
  }
  tick_parts(physics, time, dt);

  imu_accum_ += dt;
  if (imu_accum_ + 1e-12 >= kImuPeriod) {
    const double imu_dt = imu_accum_;
    imu_accum_ = 0.0;
    sample_imu(time, imu_dt);
  }
  scan_accum_ += dt;
  if (scan_accum_ + 1e-12 >= kScanPeriod) {
    scan_accum_ = 0.0;
    sample_scan(time);
  }
  camera_clock_.step(time, dt);  // 카메라 시뮬이 이 시각의 장면을 찍는다 (잠금 밖 — 콜백이 관절값을 읽는다)
}

// 물리 없는 월드: 차동 구동 기구학 (바퀴 목표 속도 그대로 + noisy 면 미끄러짐 · 엔코더 칸)
void TurtleBot3WafflePi::move_kinematic(double dt, double left_target, double right_target) {
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    left_velocity_ = left_target;
    right_velocity_ = right_target;
    left_angle_ += left_velocity_ * dt;
    right_angle_ += right_velocity_ * dt;
    left_position_ = noisy_ ? quantize(left_angle_, kEncoderTicks) : left_angle_;
    right_position_ = noisy_ ? quantize(right_angle_, kEncoderTicks) : right_angle_;
  }

  // 정지 중에는 바퀴 슬립 잡음을 넣지 않는다. 실제 바퀴도 구동하지 않으면
  // 제자리에서 랜덤하게 굴러가지 않는다.
  const double contact_left =
      noisy_ && std::abs(left_velocity_) > 1e-6 ? left_slip_.apply(left_velocity_, rng_)
                                                : left_velocity_;
  const double contact_right =
      noisy_ && std::abs(right_velocity_) > 1e-6 ? right_slip_.apply(right_velocity_, rng_)
                                                 : right_velocity_;
  const double linear = kWheelRadius * (contact_left + contact_right) / 2.0;
  const double angular = kWheelRadius * (contact_right - contact_left) / kWheelSeparation;
  apply_motion(dt, linear, angular);
}

void TurtleBot3WafflePi::apply_motion(double dt, double linear, double angular) {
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

srf_engine::msgs::Pose2D TurtleBot3WafflePi::scan_pose() const {
  return {pose.x + lidar_mount_x_ * std::cos(pose.theta), pose.y + lidar_mount_x_ * std::sin(pose.theta), pose.theta};
}

std::map<std::string, double> TurtleBot3WafflePi::joint_positions() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return {{left_joint_, left_position_}, {right_joint_, right_position_}};
}

double TurtleBot3WafflePi::wheel(std::size_t i) const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (wheel_line_.empty()) return std::array{left_position_, right_position_, left_velocity_, right_velocity_}[i];
  return wheel_line_.read(now_ - status_delay_, [](const auto& a, const auto& b, double mix) {
    auto out = a;
    for (std::size_t k = 0; k < out.size(); ++k) out[k] = a[k] * (1.0 - mix) + b[k] * mix;
    return out;
  })[i];
}
double TurtleBot3WafflePi::left_position() const { return wheel(0); }
double TurtleBot3WafflePi::right_position() const { return wheel(1); }
double TurtleBot3WafflePi::left_velocity() const { return wheel(2); }
double TurtleBot3WafflePi::right_velocity() const { return wheel(3); }

void TurtleBot3WafflePi::set_scan_callback(std::function<void(const srf_engine::msgs::LaserScan&)> callback) {
  scan_callback_ = std::move(callback);
}

void TurtleBot3WafflePi::set_imu_callback(std::function<void(const srf_engine::msgs::Imu&)> callback) {
  imu_callback_ = std::move(callback);
}

void TurtleBot3WafflePi::sample_scan(double time) {
  const double inc = kTwoPi / kScanBeams;
  double sensor_x = pose.x + lidar_mount_x_ * std::cos(pose.theta);
  double sensor_y = pose.y + lidar_mount_x_ * std::sin(pose.theta);
  double sensor_z = lidar_mount_height_;
  if (const auto* physics = world != nullptr ? world->physics() : nullptr; physics != nullptr && physics->model() != nullptr && attached_) {
    const auto p = physics->body_pose(physics->body(name_prefix_ + "base_scan"));  // 실제 라이다 자리 (몸이 기울면 같이)
    sensor_x = p.x;
    sensor_y = p.y;
    sensor_z = p.z;
  }
  std::vector<double> angles(static_cast<std::size_t>(kScanBeams));
  for (int i = 0; i < kScanBeams; ++i) {
    angles[static_cast<std::size_t>(i)] = pose.theta + static_cast<double>(i) * inc;
  }
  std::vector<float> hits;
  if (world != nullptr) {
    world->ray_distances(sensor_x, sensor_y, angles, sensor_z, hits);
  } else {
    hits.assign(static_cast<std::size_t>(kScanBeams), std::numeric_limits<float>::infinity());
  }
  std::vector<float> truth = hits;
  for (auto& range : truth) {
    if (!(static_cast<double>(range) >= kScanRangeMin && static_cast<double>(range) <= kScanRangeMax)) {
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
    if (!(distance >= kScanRangeMin && distance <= kScanRangeMax)) {
      range = std::numeric_limits<float>::infinity();
    } else if (noisy_) {
      std::uniform_real_distribution<double> uniform(0.0, 1.0);
      if (uniform(rng_) < lidar_dropout_) {
        range = std::numeric_limits<float>::infinity();
      } else {
        range = static_cast<float>(lidar_range_.apply(distance, rng_));
      }
    }
  }
  srf_engine::msgs::LaserScan scan;
  scan.header.stamp = time;
  scan.header.frame_id = "base_scan";
  scan.angle_min = 0.0;
  scan.angle_max = kTwoPi - inc;
  scan.angle_increment = inc;
  scan.range_min = kScanRangeMin;
  scan.range_max = kScanRangeMax;
  scan.ranges = std::move(hits);
  if (scan_callback_) {
    scan_callback_(scan);
  }
}

void TurtleBot3WafflePi::sample_imu(double time, double imu_dt) {
  const double true_linear = last_linear_velocity_;
  const double true_angular = last_angular_velocity_;

  double measured_angular = true_angular;
  if (noisy_) {
    std::normal_distribution<double> walk(0.0, 1.0);
    bias_walk_ += walk(rng_) * gyro_bias_walk_ * std::sqrt(imu_dt);
    measured_angular = gyro_.apply(true_angular, rng_) + bias_walk_;
  }
  yaw_error_ += (measured_angular - true_angular) * imu_dt;
  integrated_time_ += imu_dt;

  const double yaw = pose.theta + yaw_error_;
  const double forward_accel = imu_dt > 0.0 ? (true_linear - last_imu_linear_velocity_) / imu_dt : 0.0;
  const double lateral_accel = true_linear * true_angular;
  last_imu_linear_velocity_ = true_linear;
  const double measured_forward_accel = noisy_ ? accel_.apply(forward_accel, rng_) : forward_accel;
  const double measured_lateral_accel = noisy_ ? accel_.apply(lateral_accel, rng_) : lateral_accel;
  const double gravity = world != nullptr ? world->gravity() : 9.81;

  srf_engine::msgs::Imu imu;
  imu.header.stamp = time;
  imu.header.frame_id = "imu_link";
  imu.orientation = srf_engine::math::from_yaw(yaw);
  imu.angular_velocity = {0.0, 0.0, measured_angular};
  imu.linear_acceleration = {measured_forward_accel, measured_lateral_accel,
                             noisy_ ? accel_.apply(gravity, rng_) : gravity};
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

}  // namespace srf_simulator::robots::robotis
