#pragma once

#include <array>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/robots/turtlebot/turtlebot.hpp"

namespace srf_simulator {

// TurtleBot3 Waffle Pi + OpenMANIPULATOR-X (관절 4 + 그리퍼), 그리퍼 위에 RealSense. 모델은 data/turtlebot_manipulator.urdf.
// 팔은 목표 각을 정해진 빠르기로 따라간다 (힘 · 충돌 · 물건 집기는 흉내 내지 않는다). 주행 · 라이다 · IMU 는 TurtleBot 그대로.
// 카메라 영상은 만들지 않는다 — camera_optical_pose() 가 주는 자리에서 쓰는 쪽이 그린다.
// + 팔 장착 자리 (ArmMount): 모터 보드 시뮬 (opencr-srf/sim) 이 관절 명령을 주고 상태를 읽는다
class TurtleBotManipulator : public TurtleBot, public mounts::ArmMount {
 public:
  using Arm = std::array<double, 5>;  // joint1 ~ joint4 (rad), 그리퍼 (m, 한쪽 손가락이 벌어진 거리)

  explicit TurtleBotManipulator(bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt);

  void tick(double time, double dt) override;
  [[nodiscard]] std::string kind() const override { return "turtlebot3_manipulator"; }
  [[nodiscard]] RobotState state() const override;
  [[nodiscard]] std::map<std::string, double> joint_positions() const override;  // 바퀴 + joint1 ~ 4 + gripper_left_joint · gripper_right_joint

  void set_arm_target(const Arm& target);  // 한계 안으로 자른다
  void set_arm_command(const std::vector<double>& target) override;  // ArmMount: 관절 넷 + 그리퍼 (모자라면 지금 목표 그대로)
  [[nodiscard]] mounts::ArmState arm_state() const override;
  [[nodiscard]] Arm arm_target() const;
  [[nodiscard]] Arm arm_positions() const;

  // 월드 좌표의 자세 (URDF 와 같은 사슬로 계산): 그리퍼 위 카메라의 광학 프레임 (camera_rgb_optical_frame: z 앞 · x 오른쪽 · y 아래)
  [[nodiscard]] srf_engine::msgs::Transform camera_optical_pose() const;
  // 관절 자리 (link1 · link2 · link3 · link4 · link5 · 그리퍼 끝 · 카메라), 월드 좌표 — 그리기용
  [[nodiscard]] std::vector<srf_engine::msgs::Vector3> arm_points() const;

  static constexpr double kJointSpeed = 1.5;      // rad/s
  static constexpr double kGripperSpeed = 0.03;   // m/s
  static constexpr Arm kLower{-2.83, -1.79, -0.94, -1.79, -0.010};
  static constexpr Arm kUpper{2.83, 1.57, 1.38, 2.04, 0.019};
  static constexpr Arm kHome{0.0, -0.6, 0.2, 0.9, 0.010};  // 카메라가 앞을 0.5 rad 내려다본다

 private:
  struct Chain;
  [[nodiscard]] Chain chain() const;

  mutable std::mutex arm_mutex_;
  Arm arm_target_ = kHome;
  Arm arm_ = kHome;
};

}  // namespace srf_simulator
