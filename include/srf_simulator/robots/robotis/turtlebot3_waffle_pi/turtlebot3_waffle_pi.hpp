#pragma once

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/mounts/camera_mount.hpp"
#include "srf_simulator/mounts/drive_mount.hpp"
#include "srf_simulator/mounts/lidar_mount.hpp"
#include "srf_simulator/objects/urdf/urdf_object.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/robots/delay_line.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator::robots {

struct Noise {
  double sigma = 0.0;
  double bias = 0.0;
  double scale = 0.0;

  [[nodiscard]] double apply(double value, std::mt19937& rng) const {
    if (sigma == 0.0 && bias == 0.0 && scale == 0.0) {
      return value;
    }
    std::normal_distribution<double> normal(0.0, 1.0);
    return value * (1.0 + scale) + bias + normal(rng) * sigma;
  }

  [[nodiscard]] double variance() const { return sigma * sigma + bias * bias; }
};

}  // namespace srf_simulator::robots

namespace srf_simulator::robots::robotis {

// ROBOTIS TurtleBot3 Waffle Pi: 차동 구동, LDS-01 라이다, MPU-9250 IMU, 차체 앞 Pi 카메라.
//   몸 설명 = data/robots/robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf (기본, 다른 URDF 를 줄 수 있다).
//   - 3D 물리 월드 (World::enable_physics): URDF 를 MuJoCo 몸으로 붙이고 바퀴 속도 모터로 굴린다 — 미끄러짐 · 부딪힘은 물리가 정한다
//   - 물리 없는 월드: 차동 구동 기구학 (noisy 면 바퀴 미끄러짐 · 엔코더 칸 · 자이로 · 라이다 잡음)
// srf 토픽과 무관하고 월드의 시계(tick)만 받는다. 하드웨어 시뮬 플러그인이 붙는 자리 (srf_simulator/mounts):
//   바퀴 · IMU (DriveMount) · 라이다 (LidarMount) · 카메라 (CameraMount)
class TurtleBot3WafflePi : public SimulatorRobot, public mounts::DriveMount, public mounts::LidarMount, public mounts::CameraMount {
 public:
  explicit TurtleBot3WafflePi(bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt, std::string urdf_path = default_urdf());
  explicit TurtleBot3WafflePi(const ObjectConfig& config, bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt) : TurtleBot3WafflePi(noisy, seed, config.urdf) { configure(config), links_changed(config.links, {}); }
  ~TurtleBot3WafflePi() override;

  [[nodiscard]] static std::string default_urdf();  // srf-simulator 가 주는 Waffle Pi URDF 의 경로
  [[nodiscard]] const std::string& urdf_path() const { return urdf_path_; }

  [[nodiscard]] RobotState state() const override;
  void set_command(const srf_engine::msgs::Twist& command) override;
  void set_wheel_torque(bool enabled) override { later([this, enabled] { wheel_torque_.store(enabled); }); }
  bool apply(const ObjectConfig& config) override;  // link 값까지. true = 모델을 다시 만든다 (radius · shape · pose)
  void apply(const RobotConfig& config) override;
  [[nodiscard]] srf_engine::msgs::Twist command() const;
  void tick(double time, double dt) override;
  void sync(const Physics& physics) override;
  [[nodiscard]] std::string kind() const override { return "turtlebot3_waffle_pi"; }

  [[nodiscard]] std::map<std::string, double> joint_positions() const override;
  [[nodiscard]] double left_position() const override;
  [[nodiscard]] double right_position() const override;
  [[nodiscard]] double left_velocity() const override;
  [[nodiscard]] double right_velocity() const override;
  [[nodiscard]] srf_engine::msgs::Pose2D base_pose() const override { return pose; }
  void set_camera_callback(const void* camera, std::function<void(double)> callback) override { camera_clock_.set(camera, std::move(callback)); }  // 30 Hz
  [[nodiscard]] srf_engine::msgs::Pose2D scan_pose() const;

  void set_scan_callback(std::function<void(const srf_engine::msgs::LaserScan&)> callback) override;
  void set_imu_callback(std::function<void(const srf_engine::msgs::Imu&)> callback) override;

  static constexpr double kWheelRadius = 0.033;
  static constexpr double kWheelSeparation = 0.288;
  static constexpr double kBodyRadius = 0.22;          // 물리 없는 월드의 2D 몸 (팔을 편 Nav2 footprint 와 같은 어림)
  static constexpr double kPhysicsBodyRadius = 0.133;  // 물리 월드: 차체 상자 (URDF base 0.266 x 0.266) 의 내접원 — 0.22 면 바닥 물건이 허공에서 밀린다
  static constexpr double kBodyHeight = 0.141;
  static constexpr double kLidarMountX = -0.064;
  static constexpr double kLidarMountHeight = 0.132;
  static constexpr int kScanBeams = 360;
  static constexpr double kScanPeriod = 0.1;
  static constexpr double kScanRangeMin = 0.12;
  static constexpr double kScanRangeMax = 3.5;
  static constexpr double kImuPeriod = 0.01;
  static constexpr int kEncoderTicks = 4096;
  static constexpr double kWheelStallTorque = 3.0;  // N·m (바퀴 Dynamixel XM430-W210)

 protected:
  // 물리 몸 이름의 앞머리 (로봇마다 다르다): 한 월드에 로봇이 여럿이어도 MuJoCo 의 몸 · 관절 · 모터 이름이 겹치지 않는다. 이름을 찾을 때 이 앞머리를 붙인다
  [[nodiscard]] const std::string& name_prefix() const { return name_prefix_; }
  // 물리 몸을 붙일 때 (처음 tick 에서 한 번): 파생 로봇이 제 부품을 손본다.
  //   prepare_body = URDF 에서 읽은 로봇 spec (월드에 붙이기 전) · add_motors = 월드 spec (붙인 뒤, 모터를 더한다)
  virtual void prepare_body(mjSpec* /*robot*/) {}
  // 월드에 붙은 뒤 (몸 · 관절 이름에 앞머리가 달렸다)
  virtual void body_attached(Physics& /*physics*/) {}
  virtual void add_motors(mjSpec* /*world*/) {}
  // 설정의 link 값이 바뀐다 (만들 때는 before 가 비었다): 물리 모델 밖의 값 (엔코더 · 처음 자세) 을 파생 로봇이 받는다. 못 하는 값이면 std::runtime_error
  virtual void links_changed(const LinkConfigs& now, const LinkConfigs& before);
  // 명령이 모터에 닿을 때 (command_delay 뒤의 걸음) 부른다. 늦음이 0 이면 지금
  void later(std::function<void()> command);
  // 물리 걸음의 시각, 그리고 지금 읽히는 값의 시각 (status_delay 앞)
  [[nodiscard]] double now() const { return now_; }
  [[nodiscard]] double status_delay() const { return status_delay_; }
  [[nodiscard]] double current_ratio() const { return current_ratio_; }

  // 매 tick 바퀴 명령 뒤, 센서 전: 파생 로봇의 부품 (팔 …) 을 움직인다. physics = nullptr 이면 물리 없는 월드
  virtual void tick_parts(Physics* /*physics*/, double /*time*/, double /*dt*/) {}

  double lidar_mount_x_ = kLidarMountX;  // 물리 없는 월드의 라이다 자리 (물리 월드는 URDF 의 base_scan)
  double lidar_mount_height_ = kLidarMountHeight;

 private:
  void attach_physics(Physics& physics);  // URDF → MuJoCo 몸 + 바퀴 모터
  void sample_scan(double time);
  void sample_imu(double time, double imu_dt);
  void move_kinematic(double dt, double left_target, double right_target);
  void apply_motion(double dt, double linear, double angular);

  // status_delay 만큼 앞의 바퀴 값: 왼 · 오른 각, 왼 · 오른 속도
  [[nodiscard]] double wheel(std::size_t i) const;

  UrdfLinks links_;
  RobotConfig robot_;
  std::string left_link_ = "wheel_left_link", right_link_ = "wheel_right_link";      // drive 의 두 바퀴
  std::string left_joint_ = "wheel_left_joint", right_joint_ = "wheel_right_joint";  // 그 관절
  std::atomic<double> now_{0.0}, command_delay_{0.0}, status_delay_{0.0}, left_ratio_{1.0}, right_ratio_{1.0}, current_ratio_{1.0};
  std::deque<std::pair<double, std::function<void()>>> commands_;  // (닿는 시각, 명령), command_mutex_
  DelayLine<std::array<double, 4>> wheel_line_;                     // state_mutex_

  std::string urdf_path_;
  bool attached_ = false;
  std::string name_prefix_;  // 물리 이름 앞머리 — 물리 몸을 붙일 때 정한다 (Physics::claim_robot_prefix)
  mjSpec* robot_spec_ = nullptr;  // URDF 에서 읽은 spec (월드 spec 에 붙인 원본)

  mutable std::mutex command_mutex_;
  mutable std::mutex state_mutex_;
  srf_engine::msgs::Twist command_;
  std::atomic<bool> wheel_torque_{true};

  bool noisy_ = false;
  std::mt19937 rng_;
  Noise left_slip_{0.05, 0.0, -0.01};
  Noise right_slip_{0.05, 0.0, 0.015};
  Noise gyro_{0.01, 0.005, 0.0};
  Noise accel_{0.05, 0.02, 0.0};
  Noise lidar_range_{0.01, 0.0, 0.0};
  double lidar_dropout_ = 0.01;
  double gyro_bias_walk_ = 2e-5;

  double left_angle_ = 0.0;
  double right_angle_ = 0.0;
  double left_position_ = 0.0;
  double right_position_ = 0.0;
  double left_velocity_ = 0.0;
  double right_velocity_ = 0.0;

  mounts::CameraClock camera_clock_;
  double imu_accum_ = 0.0;
  double scan_accum_ = 0.0;
  double yaw_error_ = 0.0;
  double bias_walk_ = 0.0;
  double integrated_time_ = 0.0;
  double last_linear_velocity_ = 0.0;
  double last_angular_velocity_ = 0.0;
  double last_imu_linear_velocity_ = 0.0;

  std::function<void(const srf_engine::msgs::LaserScan&)> scan_callback_;
  std::function<void(const srf_engine::msgs::Imu&)> imu_callback_;
  std::vector<float> truth_scan_ranges_;
  srf_engine::msgs::Pose2D truth_scan_pose_;
};

}  // namespace srf_simulator::robots::robotis
