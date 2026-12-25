#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/mounts/camera_mount.hpp"
#include "srf_simulator/config/robot_config.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/robots/urdf_robot_visualizer.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator::robots {

// 나는 로봇 (간단한 쿼드콥터): 몸 좌표 속도 명령 (linear x · y · z, angular z) 을 따라 난다. 크기 · 빠르기는 RobotConfig 의 body · fly (예: drone), 모양은 URDF. 뜨면 fly.altitude 까지 올라가 그 높이를 지키고,
// linear.z 로 높이를 바꾼다. 기울기 (roll · pitch) · 프로펠러 힘은 흉내 내지 않는다 — 자리 · 높이 · yaw 만 움직인다.
// 충돌: 자기 높이에 걸리는 벽 · 물체만 막는다 (낮은 것은 넘어간다). 센서는 자기 odom (비행 컨트롤러의 추정: 잡음이 켜지면 조금씩 흘러간다) 뿐 —
// 카메라 · 라이다는 쓰는 쪽이 pose · z 로 붙인다. srf 토픽과 무관하고 월드의 시계 (tick) 만 받는다.
// 카메라 장착 자리 (CameraMount): 카메라 시뮬이 떠 있는 높이 (base_height) 까지 더해 찍는다
class FlyingRobot : public SimulatorRobot, public mounts::CameraMount {
 public:
  FlyingRobot(const RobotConfig& robot, const std::string& urdf_path, bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt);
  FlyingRobot(const ObjectConfig& body, const RobotConfig& robot, bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt) : FlyingRobot(robot, body.urdf, noisy, seed) { configure(body); }

  using SimulatorRobot::apply;
  void apply(const RobotConfig& config) override;
  [[nodiscard]] const RobotConfig& robot() const { return robot_; }

  [[nodiscard]] RobotState state() const override;
  void set_command(const srf_engine::msgs::Twist& command);
  [[nodiscard]] srf_engine::msgs::Twist command() const;
  void tick(double time, double dt) override;
  [[nodiscard]] std::string kind() const override { return urdf_name_; }
  [[nodiscard]] bool holonomic() const override { return true; }  // 옆 · 위아래로도 난다

  // odom 좌표 (출발 자리가 원점) 의 자세 · 몸 좌표 속도, fly.odom_period 마다. frame_id "odom", child_frame_id "base_link"
  void set_odom_callback(std::function<void(const srf_engine::msgs::Odometry&)> callback);
  // CameraMount
  void set_camera_callback(const void* camera, std::function<void(double)> callback) override { camera_clock_.set(camera, std::move(callback)); }  // 30 Hz
  [[nodiscard]] srf_engine::msgs::Pose2D base_pose() const override { return pose; }
  [[nodiscard]] std::map<std::string, double> joint_positions() const override { return {}; }  // 움직이는 관절이 없다
  [[nodiscard]] double base_height() const override { return z; }

 private:
  [[nodiscard]] std::vector<Wall> solids_around() const;
  void collide();

  mutable std::mutex command_mutex_;
  srf_engine::msgs::Twist command_;
  bool noisy_ = false;
  std::mt19937 rng_;
  RobotConfig robot_;
  FlyConfig fly_;
  std::string urdf_name_;
  UrdfRobotVisualizer visualizer_;
  double altitude_target_ = 0.0;
  double vx_ = 0.0, vy_ = 0.0, vz_ = 0.0, wz_ = 0.0;      // 실제 속도 (몸 좌표, wz 는 yaw 빠르기)
  double odom_x_ = 0.0, odom_y_ = 0.0, odom_yaw_ = 0.0;  // 추정 (odom 좌표)
  double gyro_bias_ = 0.0;
  double odom_accum_ = 0.0;
  std::function<void(const srf_engine::msgs::Odometry&)> odom_callback_;
  mounts::CameraClock camera_clock_;
};

}  // namespace srf_simulator::robots
