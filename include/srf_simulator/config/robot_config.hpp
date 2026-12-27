#pragma once
#include "srf_simulator/config/object_config.hpp"

namespace srf_simulator {

// 부품 하나에 속하지 않는 물성. 비우면 1 배 · 늦음 없음
struct RobotPhysics {
  std::optional<double> left_speed_ratio, right_speed_ratio;  // 명령한 바퀴 속도 대비 실제
  std::optional<double> current_ratio;                        // 팔 모터: 읽는 힘 (전류) = 참 힘 × 이 값
  std::optional<double> command_delay, status_delay;          // s: 명령이 모터에 닿기까지, 잰 값이 닿기까지
  bool operator==(const RobotPhysics&) const = default;
};

// 모터: 위치 모터 = gain · (목표 − q) − speed_gain · q̇, 바퀴 (속도 모터) = gain · (목표 속도 − q̇). 힘은 max_force (N·m · N) 까지
struct MotorConfig {
  double gain = 0.0, speed_gain = 0.0, max_force = 0.0;
  double max_speed = 0.0;          // rad/s: 바퀴 모터가 낼 수 있는 가장 빠른 속도 (0 = 한계 없음)
  std::optional<double> armature;  // kg·m²: 감속기를 거친 회전자 관성 (비우면 body.joint_armature)
  bool operator==(const MotorConfig&) const = default;
};

// 몸 (URDF 에 없는 값)
struct BodyConfig {
  double radius = 0.0, height = 0.0;                    // m: 위에서 본 크기와 키 (화면에서 집기, 물리 없는 월드의 부딪힘)
  std::string link;                                     // 몸통의 link (팔이 상판에 실은 물체를 알아본다)
  std::optional<std::array<double, 3>> center_of_mass;  // 그 link 의 무게 중심 (URDF 의 값이 틀릴 때)
  double friction = 0.6, joint_damping = 0.0, joint_armature = 0.0;
  bool operator==(const BodyConfig&) const = default;
};

// 차동 구동. 바퀴 둘의 link 는 RobotConfig::left · right
struct DriveConfig {
  double wheel_radius = 0.0, wheel_separation = 0.0;  // m: 제어기가 믿는 크기
  double tire_friction = 1.0;
  struct Rubber {
    double elasticity = 0.0, thickness = 0.0;  // MPa · m
    bool operator==(const Rubber&) const = default;
  };
  std::optional<Rubber> tire;  // 실린 무게만큼 눌린다. 없으면 딱딱하다
  MotorConfig motor;
  struct Caster {
    double radius = 0.0, friction = 0.0;
    bool operator==(const Caster&) const = default;
  };
  std::map<std::string, Caster> casters;  // link → 미끄러지는 구
  bool operator==(const DriveConfig&) const = default;
};

struct LidarConfig {
  std::string link;  // 이 link 의 자리에서 한 바퀴. 스캔의 frame 이름이기도 하다
  double beams = 360.0, period = 0.1, min_range = 0.0, max_range = 0.0;
  bool operator==(const LidarConfig&) const = default;
};

struct ImuConfig {
  std::string link;
  double period = 0.01;
  bool operator==(const ImuConfig&) const = default;
};

struct GripperConfig {
  std::string left, right;  // 손가락의 link. 오른 손가락은 왼쪽과 같은 목표를 받는다
  MotorConfig motor;        // 손가락마다
  double hand_speed = 0.0;  // m/s: 조종 패널로 움직일 때
  // 손가락 끝의 평평한 패드 (부딪히는 모양. 손가락 메시는 화면에만): 안쪽 면이 손가락 link 의 y = 0
  std::array<double, 3> pad_size{};  // m: 길이 (x) · 두께 (y) · 높이 (z)
  double pad_x = 0.0, pad_friction = 1.0, pad_twist_friction = 0.0, pad_contact_time = 0.005;
  bool operator==(const GripperConfig&) const = default;
};

struct ArmConfig {
  std::vector<std::pair<std::string, MotorConfig>> joints;  // URDF 의 관절 이름 (밑동부터). 한계는 URDF 의 것
  double profile_speed = 0.0, profile_acceleration = 0.0;   // rad/s · rad/s²: 목표로 바로 뛰지 않고 이만큼씩 간다
  double hand_speed = 0.0;                                  // rad/s: 조종 패널로 움직일 때
  std::string tool;                                         // 손끝의 link (legs 는 비우면 몸통)
  std::string srdf;                                         // 자기 충돌에서 뺄 쌍. 비면 자기 충돌을 안 본다
  std::optional<GripperConfig> gripper;
  bool operator==(const ArmConfig&) const = default;
};

// 나는 로봇: 자리 · 높이 · yaw 만 움직인다 (기울기 · 프로펠러 힘은 흉내 내지 않는다)
struct FlyConfig {
  double altitude = 0.0, max_altitude = 0.0, climb_speed = 0.0;  // m · m · m/s
  double response_time = 0.0, odom_period = 0.0;                 // s
  bool operator==(const FlyConfig&) const = default;
};

// 센서 · 바퀴의 잡음 (로봇을 noisy 로 만들었을 때만 쓴다). spread = 표준편차
struct NoiseConfig {
  double wheel_spread = 0.0, left_wheel_scale = 0.0, right_wheel_scale = 0.0, encoder_ticks = 0.0;
  double gyro_spread = 0.0, gyro_bias = 0.0, gyro_walk = 0.0, accel_spread = 0.0, accel_bias = 0.0;
  double lidar_spread = 0.0, lidar_dropout = 0.0;
  double speed_spread = 0.0, speed_scale = 0.0;  // 나는 로봇이 잰 제 속도
  bool operator==(const NoiseConfig&) const = default;
};

// 로봇 하나 = 파일 하나: 몸 (urdf · 자리 · link 의 물성) 과 그 몸을 움직이는 법 (바퀴 · 모터 · 센서 · 팔 · 다리).
//   robots: {pak: {extends: package://srf_simulator/robots/turtlebot3_manipulation.yaml, pose: {x: 1, y: 2}}}
struct RobotConfig {
  std::string name;                // 앱이 묶는 이름이자 월드에서의 이름 (pak)
  ObjectConfig object;             // 몸. 이름은 위의 것과 같다
  std::string left, right;         // drive: 두 바퀴의 link
  BodyConfig body;
  std::optional<DriveConfig> drive;
  std::optional<LidarConfig> lidar;
  std::optional<ImuConfig> imu;
  std::optional<ArmConfig> arm;
  std::optional<ArmConfig> legs;   // 다리로 서는 몸: 온몸의 관절 (팔 · 허리까지) 이 여기 있고 몸통은 고정되지 않는다. 다른 것과 같이 적지 않는다
  std::optional<FlyConfig> fly;    // 다른 것과 같이 적지 않는다
  NoiseConfig noise;
  RobotPhysics physics;

  // 로봇 파일 하나 (월드 없이: 코드로 놓는 로봇). path = 파일이나 package://srf_simulator/robots/<이름>.yaml. 이름은 파일의 이름
  static RobotConfig load(const std::string& path, const Paths& paths);
  // 도는 중에 바꿀 수 있는 것 (object · physics) 말고는 같은가
  [[nodiscard]] bool same_build(const RobotConfig& other) const;
};

}  // namespace srf_simulator
