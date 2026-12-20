#include "srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp"

#include <cstdio>
#include <fstream>
#include <sstream>

#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_simulator/robots/urdf_robot_visualizer.hpp"

namespace srf_simulator::robots::robotis {

TurtleBot3Manipulation::TurtleBot3Manipulation(bool noisy, std::optional<std::uint32_t> seed, std::string urdf_path, std::string srdf_path)
    : TurtleBot3WafflePi(noisy, seed, urdf_path), arm_(urdf_path, srdf_path) {
  arm_.set_name_prefix(name_prefix());  // 팔의 물리 이름도 이 로봇의 앞머리를 단다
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
  arm_.set_controller_target(q);
}

std::array<double, 3> TurtleBot3Manipulation::tcp_world() const {
  const auto* physics = world != nullptr ? world->physics() : nullptr;
  if (physics == nullptr || physics->model() == nullptr) return {pose.x, pose.y, 0.0};
  return arm_.tcp_world(physics);
}

}  // namespace srf_simulator::robots::robotis
