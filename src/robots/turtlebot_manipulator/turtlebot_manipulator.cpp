#include "srf_simulator/robots/turtlebot_manipulator/turtlebot_manipulator.hpp"

#include <algorithm>
#include <cmath>

#include "srf_engine/math.hpp"

namespace srf_simulator {

namespace {
using srf_engine::math::compose;
using srf_engine::math::from_rpy;
using srf_engine::msgs::Transform;
constexpr double kPi = 3.14159265358979323846;
}  // namespace

// 링크마다의 월드 자세. 숫자는 data/turtlebot_manipulator.urdf 의 joint origin 과 같아야 한다 (TF 와 카메라가 같은 자리를 보게)
struct TurtleBotManipulator::Chain {
  Transform link1, link2, link3, link4, link5, tip, camera, optical;
};

TurtleBotManipulator::TurtleBotManipulator(bool noisy, std::optional<std::uint32_t> seed) : TurtleBot(noisy, seed) { height = 0.40; }

TurtleBotManipulator::Chain TurtleBotManipulator::chain() const {
  const Arm q = arm_positions();
  Chain c;
  const Transform base_link = compose({{pose.x, pose.y, 0.0}, srf_engine::math::from_yaw(pose.theta)}, {{0.0, 0.0, 0.010}, {}});
  c.link1 = compose(base_link, {{-0.092, 0.0, 0.091}, {}});
  c.link2 = compose(c.link1, {{0.012, 0.0, 0.017}, from_rpy(0.0, 0.0, q[0])});
  c.link3 = compose(c.link2, {{0.0, 0.0, 0.0595}, from_rpy(0.0, q[1], 0.0)});
  c.link4 = compose(c.link3, {{0.024, 0.0, 0.128}, from_rpy(0.0, q[2], 0.0)});
  c.link5 = compose(c.link4, {{0.124, 0.0, 0.0}, from_rpy(0.0, q[3], 0.0)});
  c.tip = compose(c.link5, {{0.126, 0.0, 0.0}, {}});
  c.camera = compose(c.link5, {{0.070, 0.0, 0.050}, {}});
  c.optical = compose(c.camera, {{0.0, 0.0, 0.0}, from_rpy(-kPi / 2, 0.0, -kPi / 2)});
  return c;
}

void TurtleBotManipulator::tick(double time, double dt) {
  TurtleBot::tick(time, dt);
  if (dt <= 0.0) return;
  std::lock_guard<std::mutex> lock(arm_mutex_);
  for (std::size_t i = 0; i < arm_.size(); ++i) {
    const double step = (i < 4 ? kJointSpeed : kGripperSpeed) * dt;
    arm_[i] += std::clamp(arm_target_[i] - arm_[i], -step, step);
  }
}

void TurtleBotManipulator::set_arm_target(const Arm& target) {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  for (std::size_t i = 0; i < target.size(); ++i) arm_target_[i] = std::clamp(target[i], kLower[i], kUpper[i]);
}

TurtleBotManipulator::Arm TurtleBotManipulator::arm_target() const {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  return arm_target_;
}

TurtleBotManipulator::Arm TurtleBotManipulator::arm_positions() const {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  return arm_;
}

std::map<std::string, double> TurtleBotManipulator::joint_positions() const {
  auto joints = TurtleBot::joint_positions();
  const Arm q = arm_positions();
  joints["joint1"] = q[0], joints["joint2"] = q[1], joints["joint3"] = q[2], joints["joint4"] = q[3];
  joints["gripper_left_joint"] = q[4], joints["gripper_right_joint"] = q[4];
  return joints;
}

srf_engine::msgs::Transform TurtleBotManipulator::camera_optical_pose() const { return chain().optical; }

std::vector<srf_engine::msgs::Vector3> TurtleBotManipulator::arm_points() const {
  const Chain c = chain();
  return {c.link1.translation, c.link2.translation, c.link3.translation, c.link4.translation, c.link5.translation, c.tip.translation, c.camera.translation};
}

RobotState TurtleBotManipulator::state() const {
  RobotState result = TurtleBot::state();
  result.joints = joint_positions();
  const Chain c = chain();
  const auto box = [&](const Transform& link, double x, double y, double z, std::array<double, 3> size, std::array<double, 3> color) {
    RobotVisual v;
    v.type = RobotVisualType::Box;
    v.transform = compose(link, {{x, y, z}, {}});
    v.size = size, v.color = color;
    result.visuals.push_back(v);
  };
  const std::array<double, 3> dark{0.20, 0.21, 0.24}, red{0.80, 0.25, 0.20};
  box(c.link2, 0.0, 0.0, 0.030, {0.04, 0.04, 0.06}, dark);
  box(c.link3, 0.012, 0.0, 0.064, {0.03, 0.03, 0.13}, dark);
  box(c.link4, 0.062, 0.0, 0.0, {0.124, 0.03, 0.03}, dark);
  box(c.link5, 0.050, 0.0, 0.0, {0.10, 0.06, 0.03}, dark);
  box(c.camera, 0.0, 0.0, 0.0, {0.025, 0.09, 0.025}, red);
  return result;
}

void TurtleBotManipulator::set_arm_command(const std::vector<double>& target) {
  Arm arm = arm_target();
  for (std::size_t i = 0; i < arm.size() && i < target.size(); ++i) arm[i] = target[i];
  set_arm_target(arm);
}

mounts::ArmState TurtleBotManipulator::arm_state() const {
  const Arm q = arm_positions();
  mounts::ArmState state;
  state.position.assign(q.begin(), q.end());
  state.velocity.assign(q.size(), 0.0);  // 운동학 팔: 힘 · 속도는 재지 않는다
  state.effort.assign(q.size(), 0.0);
  return state;
}

}  // namespace srf_simulator
