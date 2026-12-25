#include "srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_simulator/robots/urdf_robot_visualizer.hpp"

namespace srf_simulator::robots::robotis {

TurtleBot3Manipulation::TurtleBot3Manipulation(bool noisy, std::optional<std::uint32_t> seed, std::string urdf_path, std::string srdf_path)
    : TurtleBot3WafflePi(noisy, seed, urdf_path), arm_(urdf_path, srdf_path) {
  lidar_mount_x_ = kLidarMountX;
  lidar_mount_height_ = kLidarMountHeight;
  std::ifstream stream(urdf_path);
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  try {
    visualizer_ = std::make_unique<UrdfRobotVisualizer>(buffer.str());
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[turtlebot3_manipulation] URDF visual 파싱 실패 (%s): %s\n", urdf_path.c_str(), error.what());
  }
}

TurtleBot3Manipulation::~TurtleBot3Manipulation() = default;

std::string TurtleBot3Manipulation::default_urdf() {
  return robots_directory() + "/robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf";
}

std::string TurtleBot3Manipulation::default_srdf() {
  return robots_directory() + "/robotis/turtlebot3_manipulation_description/srdf/turtlebot3_manipulation.srdf";
}

void TurtleBot3Manipulation::tick_parts(Physics* physics, double /*time*/, double dt) { arm_.tick(physics, dt); }

void TurtleBot3Manipulation::sync(const Physics& physics) {
  TurtleBot3WafflePi::sync(physics);
  arm_.sync(physics, world, this);
  std::lock_guard<std::mutex> lock(readings_mutex_);
  if (status_delay() > 0.0) readings_line_.push(now(), arm_.state(), status_delay());
  else readings_line_.clear();
}

void TurtleBot3Manipulation::links_changed(const LinkConfigs& next, const LinkConfigs& before) {
  static const std::array<std::string, 5> kArm{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  const auto joints = joints_of_links(urdf_path());
  std::array<double, 4> offset{};
  std::array<std::optional<double>, 5> start{};
  for (const auto& [name, link] : next) {
    if (!link.encoder_offset && !link.joint_position) continue;
    const std::string joint = joints.at(name);  // 관절이 있는 link 인지는 읽을 때 보았다
    const auto i = static_cast<std::size_t>(std::find(kArm.begin(), kArm.end(), joint) - kArm.begin());
    if (link.encoder_offset && i >= 4) throw std::runtime_error(name + ": joint.encoder.offset 은 joint1 – joint4 에만 있다");
    if (joint == "gripper_right_joint") throw std::runtime_error(name + ": 오른 손가락은 왼 손가락을 따라간다 (joint.position 은 gripper_left_link 에)");
    if (link.encoder_offset) offset[i] = *link.encoder_offset;
    const auto old = before.find(name);
    if (link.joint_position && i < 5 && (old == before.end() || old->second.joint_position != link.joint_position)) start[i] = link.joint_position;
  }
  arm_.start_at(start);
  auto target = arm_.target();
  std::lock_guard<std::mutex> lock(readings_mutex_);
  if (commanded_) {  // 모터는 읽는 각을 지킨다: 영점이 바뀌면 참 각이 움직인다
    for (std::size_t i = 0; i < 4; ++i) target[i] += encoder_offset_[i] - offset[i];
    arm_.set_controller_target(target);
  }
  encoder_offset_ = offset;
}

mounts::ArmState TurtleBot3Manipulation::arm_state() const {
  std::lock_guard<std::mutex> lock(readings_mutex_);
  auto out = readings_line_.empty() ? arm_.state() : readings_line_.read(now() - status_delay(), [](const mounts::ArmState& a, const mounts::ArmState& b, double mix) {
    auto blended = b;
    const auto blend = [&](std::vector<double>& to, const std::vector<double>& from) {
      for (std::size_t i = 0; i < to.size(); ++i) to[i] = from[i] * (1.0 - mix) + to[i] * mix;
    };
    blend(blended.position, a.position), blend(blended.velocity, a.velocity), blend(blended.effort, a.effort);
    return blended;
  });
  for (std::size_t i = 0; i < 4; ++i) out.position[i] += encoder_offset_[i], out.effort[i] *= current_ratio();
  return out;
}

std::map<std::string, double> TurtleBot3Manipulation::joint_positions() const {
  auto joints = TurtleBot3WafflePi::joint_positions();
  arm_.add_joint_positions(joints);
  return joints;
}

RobotState TurtleBot3Manipulation::state() const {
  RobotState result = TurtleBot3WafflePi::state();
  result.joints = joint_positions();
  if (visualizer_) result.visuals = visualizer_->visuals(pose, result.joints);
  return result;
}

void TurtleBot3Manipulation::set_arm_command(const std::vector<double>& target) {
  Joints q{};
  for (std::size_t i = 0; i < q.size() && i < target.size(); ++i) q[i] = target[i];
  later([this, q] {
    Joints actual = q;
    std::lock_guard<std::mutex> lock(readings_mutex_);
    for (std::size_t i = 0; i < 4; ++i) actual[i] -= encoder_offset_[i];
    commanded_ = true;
    arm_.set_controller_target(actual);
  });
}

std::array<double, 3> TurtleBot3Manipulation::tcp_world() const {
  const auto* physics = world != nullptr ? world->physics() : nullptr;
  if (physics == nullptr || physics->model() == nullptr) return {pose.x, pose.y, 0.0};
  return arm_.tcp_world(physics);
}

}  // namespace srf_simulator::robots::robotis
