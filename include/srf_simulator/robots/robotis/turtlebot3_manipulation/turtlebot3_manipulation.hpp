#pragma once

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/robots/robotis/open_manipulator_x/open_manipulator_x.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_waffle_pi/turtlebot3_waffle_pi.hpp"

namespace srf_simulator::robots {
class UrdfRobotVisualizer;
}

namespace srf_simulator::robots::robotis {

// ROBOTIS TurtleBot3 Manipulation = TurtleBot3WafflePi (바퀴 · LDS · IMU · Pi 카메라) + OpenManipulatorX (차체 위 팔).
//   몸 설명 = data/robots/robotis/turtlebot3_manipulation_description (URDF = 두 부품 URDF 의 조합, SRDF = 자기 충돌에서 뺄 쌍).
//   RealSense 같은 센서를 더 단 로봇은 이 클래스를 상속하고, URDF · SRDF 를 제 폴더에 복사해 고친 것을 준다.
//   팔 장착 자리 (ArmMount): 모터 보드 시뮬 (opencr-srf/sim) 이 관절 명령을 주고 상태를 읽는다
class TurtleBot3Manipulation : public TurtleBot3WafflePi, public mounts::ArmMount {
 public:
  using Joints = OpenManipulatorX::Joints;

  explicit TurtleBot3Manipulation(bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt, std::string urdf_path = default_urdf(),
                                  std::string srdf_path = default_srdf());
  explicit TurtleBot3Manipulation(const ObjectConfig& config, bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt) : TurtleBot3Manipulation(noisy, seed, config.urdf) { configure(config), links_changed(config.links, {}); }
  ~TurtleBot3Manipulation() override;

  [[nodiscard]] static std::string default_urdf();
  [[nodiscard]] static std::string default_srdf();

  [[nodiscard]] std::string kind() const override { return "turtlebot3_manipulation"; }
  [[nodiscard]] RobotState state() const override;  // 모양 = URDF visual (관절값대로)
  [[nodiscard]] std::map<std::string, double> joint_positions() const override;  // 바퀴 + joint1 ~ 4 + gripper_left_joint · gripper_right_joint
  void sync(const Physics& physics) override;

  [[nodiscard]] OpenManipulatorX& arm() { return arm_; }
  [[nodiscard]] const OpenManipulatorX& arm() const { return arm_; }
  // ArmMount: 관절 넷 + 그리퍼 (모자라면 0)
  void set_arm_command(const std::vector<double>& target) override;
  void set_arm_torque(bool enabled) override { later([this, enabled] { arm_.set_torque(enabled); }); }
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

  static constexpr double kLidarMountX = -0.024;  // 팔이 원래 LDS 자리에 선다 → LDS 를 앞으로 (URDF scan_joint)
  static constexpr double kLidarMountHeight = 0.122;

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
  OpenManipulatorX arm_;
  mutable std::mutex readings_mutex_;
  std::array<double, 4> encoder_offset_{};     // joint1 ~ 4: 읽는 각 − 참 각
  bool commanded_ = false;                     // 모터 명령을 받은 적이 있다
  DelayLine<mounts::ArmState> readings_line_;  // status_delay 만큼 앞의 값
  std::unique_ptr<UrdfRobotVisualizer> visualizer_;
};

}  // namespace srf_simulator::robots::robotis
