#pragma once

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/robots/arm.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"

namespace srf_simulator::robots {

// 팔 달린 로봇 = WheeledRobot (바퀴 · 센서. drive 가 없으면 바닥에 고정) + Arm. 예: turtlebot3_manipulation · ur5e
//   다리로 서는 로봇 (legs: spot · go2 · g1) 도 이것이다: 온몸의 관절을 Arm 이 지키고, 몸통은 고정되지 않아 밀면 버티거나 넘어진다. 걷기는 관절 명령을 주는 쪽의 일
//   센서를 더 단 로봇은 URDF 를 제 폴더에 복사해 고친 것을 준다. 움직임을 고칠 로봇은 이 클래스를 상속한다.
//   팔 장착 자리 (ArmMount): 모터 보드 시뮬 (opencr-srf/simulator) 이 관절 명령을 주고 상태를 읽는다
class ArmRobot : public WheeledRobot, public mounts::ArmMount {
 public:
  using Joints = Arm::Joints;

  explicit ArmRobot(const RobotConfig& robot, bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt);

  [[nodiscard]] std::map<std::string, double> joint_positions() const override;  // 바퀴 + 팔 + 두 손가락
  void sync(const Physics& physics) override;

  [[nodiscard]] Arm& arm() { return arm_; }
  [[nodiscard]] const Arm& arm() const { return arm_; }
  // ArmMount: 관절 + 그리퍼 (모자라면 0)
  [[nodiscard]] std::vector<std::string> arm_joints() const override { return arm_.names(); }
  void set_arm_command(const std::vector<double>& target) override;
  void set_arm_torque(bool enabled) override { later([this, enabled] { arm_.set_torque(enabled); }); }
  void set_arm_joint_torque(std::size_t joint, bool enabled) override { later([this, joint, enabled] { arm_.set_torque(joint, enabled); }); }
  [[nodiscard]] mounts::ArmState arm_state() const override;  // 모터가 읽는 값: 엔코더 영점 · 전류 비율 · 늦음까지 (참값은 joint_positions)
  // 조종 패널 · 시험이 자주 쓰는 팔 기능 (arm() 의 같은 이름)
  void set_manual_arm(bool manual) { arm_.set_manual(manual); }
  [[nodiscard]] bool manual_arm() const { return arm_.manual(); }
  void set_arm_target(const Joints& target) { arm_.set_target(target); }
  [[nodiscard]] Joints arm_target() const { return arm_.target(); }
  void set_controller_arm_target(const Joints& target) { arm_.set_controller_target(target); }
  [[nodiscard]] bool holding() const { return arm_.holding(); }
  [[nodiscard]] std::array<double, 3> tcp_world() const;
  void release_all() { arm_.release_all(); }
  [[nodiscard]] std::string arm_blocked_by() const { return arm_.blocked_by(); }

 protected:
  void prepare_body(mjSpec* robot) override {
    arm_.set_name_prefix(name_prefix());  // 팔의 물리 이름도 이 로봇의 앞머리를 단다 (앞머리는 붙이기 직전에 정해진다)
    arm_.prepare_body(robot);
  }
  void add_motors(mjSpec* world) override { arm_.add_motors(world); }
  void body_attached(Physics& physics) override { arm_.add_grip_bodies(physics); }
  void tick_parts(Physics* physics, double time, double dt) override;
  void links_changed(const LinkConfigs& now, const LinkConfigs& before) override;

 private:
  Arm arm_;
  mutable std::mutex readings_mutex_;
  std::vector<double> encoder_offset_;         // 관절마다: 읽는 각 − 참 각
  bool commanded_ = false;                     // 모터 명령을 받은 적이 있다
  DelayLine<mounts::ArmState> readings_line_;  // status_delay 만큼 앞의 값
};

// 설정대로의 로봇: arm · legs 가 있으면 ArmRobot, fly 면 FlyingRobot, 아니면 WheeledRobot. World 의 make_robot 자리에 그대로 준다
[[nodiscard]] std::unique_ptr<SimulatorRobot> make_robot(const RobotConfig& robot);

}  // namespace srf_simulator::robots
