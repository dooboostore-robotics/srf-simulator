#pragma once

#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator::robots {
class ArmCollision;
}

namespace srf_simulator::robots::robotis {

// ROBOTIS OpenMANIPULATOR-X: 관절 4 (joint1 ~ 4) + 그리퍼 (gripper_left_joint, 오른 손가락은 같이 움직인다). 혼자 서는 로봇이 아니라
//   다른 로봇 몸에 다는 부품이다 (예: TurtleBot3Manipulation). 몸 설명 = data/robots/robotis/open_manipulator_x_description/urdf/open_manipulator_x.urdf —
//   단 로봇의 URDF 가 이 링크 · 관절 이름을 그대로 품는다.
//   - 3D 물리: 관절마다 위치 모터 (Dynamixel XM430-W350, 4.1 N·m) — 실기 펌웨어처럼 사다리꼴 프로파일 (최대 속도 · 가속) 로 간 목표를 준다.
//     손가락 둘 = 위치 모터 + 힘 한도 (닫다가 물체에 닿으면 그 폭에서 멈춘다). 두 손가락이 다 닿은 물체 = 쥔 물체
//   - 물리 없는 월드: 명령한 곳에 그대로 있다
//   - SRDF 까지 주면 팔이 제 몸에 새로 닿는 자세로는 가지 않는다 (실기 서보처럼 닿은 관절만 멈춘다 — ArmCollision)
// 명령은 둘 중 하나가 쥔다: 수동 (조종 패널 — 정해진 빠르기로 목표를 따라간다) · 컨트롤러 (모터 보드 시뮬 / MoveIt — 목표 그대로)
class OpenManipulatorX {
 public:
  using Joints = std::array<double, 5>;  // joint1 ~ joint4 (rad), 그리퍼 (m, 한쪽 손가락이 벌어진 거리)

  // urdf_path · srdf_path: 이 팔을 단 로봇 전체의 몸 설명 (자기 충돌 검사용). srdf 가 비면 충돌 검사 없이
  OpenManipulatorX(const std::string& urdf_path, const std::string& srdf_path);
  ~OpenManipulatorX();

  [[nodiscard]] static std::string default_urdf();  // 팔만의 URDF (data/robots/robotis/open_manipulator_x_description)

  // 물리 몸을 붙일 때 (단 로봇이 부른다): 로봇 spec 의 손가락 · 그리퍼 한계를 손보고, 월드 spec 에 모터를 더한다
  void prepare_body(mjSpec* robot);
  void add_grip_bodies(Physics& physics) const;  // 두 손가락을 그리퍼 패드로 알린다 (ObjectPhysics::grip_friction)
  void add_motors(mjSpec* world);
  // 이 팔을 단 로봇의 물리 이름 앞머리 (TurtleBot3Manipulation 이 붙인 뒤 부른다 — 몸 · 관절 · 모터 이름을 찾을 때 붙인다)
  void set_name_prefix(std::string prefix) { name_prefix_ = std::move(prefix); }
  // 매 tick: 명령 → (충돌 검사) → 모터 목표. physics = nullptr 이면 명령한 곳에 그대로
  void tick(Physics* physics, double dt);
  // 물리 한 step 뒤: 잰 관절 · 속도 · 모터 힘 · 쥔 물체 (world 의 graspable 물체, self = 단 로봇 — 상판에 실린 물체 판정)
  void sync(const Physics& physics, World* world, const WorldObject* self);

  void set_manual(bool manual);  // 수동 (패널) ↔ 컨트롤러 (모터 보드 시뮬 · MoveIt)
  [[nodiscard]] bool manual() const;
  void set_target(const Joints& target);             // 수동
  [[nodiscard]] Joints target() const;               // 지금 쥔 쪽 (수동 · 컨트롤러) 의 목표
  void set_controller_target(const Joints& target);  // 컨트롤러 (NaN = 그 관절 명령 없음)
  void set_torque(bool enabled);                     // 끄면 관절이 힘을 내지 않고 명령도 듣지 않는다. 켜면 그때 자세를 목표로 삼는다 (실기 펌웨어 AT 와 같다)
  [[nodiscard]] mounts::ArmState state() const;
  void add_joint_positions(std::map<std::string, double>& joints) const;  // joint1 ~ 4 · gripper_left_joint · gripper_right_joint (잰 값)
  [[nodiscard]] bool holding() const { return gripping_.load(); }
  [[nodiscard]] std::array<double, 3> tcp_world(const Physics* physics) const;  // end_effector_link (손가락 사이) 의 월드 위치
  void start_at(const std::array<std::optional<double>, 5>& joints);  // 그 관절을 놓은 자리에서 지키게 한다 (몸을 놓는 것은 부르는 쪽)
  void release_all();
  [[nodiscard]] std::string blocked_by() const;  // 마지막 tick 에서 팔을 막은 충돌 ("link5↔camera_link, ...")

  // 관절 한계 = ROBOTIS 순정 (open_manipulator_x.urdf 와 같다 — 조종 패널 슬라이더 범위). 실제로 묶는 것은 URDF 의 한계 (물리)
  static constexpr Joints kLower{-2.8274, -1.7907, -0.9425, -1.7907, -0.010};
  static constexpr Joints kUpper{2.8274, 1.5708, 1.3823, 2.0420, 0.019};
  // 모터 (실물 값): 팔 XM430-W350, 그리퍼 손가락 힘 한도
  static constexpr double kArmStallTorque = 4.1;        // N·m
  static constexpr double kArmKp = 30.0, kArmKv = 1.0;  // 위치 제어 (N·m/rad, N·m·s/rad)
  // 관절 프로파일 (OpenCR 펌웨어 ARM_PROFILE_VELOCITY 60 · ARM_PROFILE_ACCELERATION 20): 60 × 0.229 rpm, 20 × 214.577 rev/min²
  static constexpr double kProfileVelocity = 60 * 0.229 * 2.0 * 3.14159265358979323846 / 60.0;    // ≈ 1.439 rad/s
  static constexpr double kProfileAccel = 20 * 214.577 * 2.0 * 3.14159265358979323846 / 3600.0;  // ≈ 7.490 rad/s²
  static constexpr double kGripForce = 10.0;  // N — 손가락마다 (닫다가 물체에 닿으면 이 힘으로 누르고 멈춘다)
  static constexpr double kGripKp = 1500.0, kGripKv = 5.0;
  static constexpr double kMaxJawOpening = 0.070;  // 손가락 최대 벌어짐 (m)
  static constexpr double kMinJawOpening = 0.020;  // 다 닫혔을 때 (관절 0) — 그리퍼 20 ~ 75 mm, 관절 0.019 에서 최대
  static constexpr double kManualJointSpeed = 1.2;     // rad/s (수동)
  static constexpr double kManualGripperSpeed = 0.03;  // m/s (수동)

 private:
  std::string name_prefix_;  // 물리 이름 앞머리 (단 로봇이 준다, 비면 그대로)
  static void step_towards(Joints& position, const Joints& target, double dt);
  void move(Joints& position, const Joints& next);  // position → next, 새로 닿는 자세는 건너뛴다 (mutex_ 잡은 채로)

  std::unique_ptr<ArmCollision> collision_;
  mutable std::mutex mutex_;
  std::string blocked_by_;
  bool manual_ = true;
  bool torque_ = true;
  Joints manual_position_{}, manual_target_{};
  Joints controller_position_{}, controller_target_{};
  Joints measured_{};                                // 물리에서 잰 관절 (명령 아님)
  Joints velocity_{};                                // 마지막 step 관절 속도 (rad/s, 그리퍼 m/s)
  Joints effort_{};                                  // 모터가 낸 힘 (N·m, 그리퍼 N)
  std::array<double, 4> profile_q_{}, profile_v_{};  // joint1 ~ 4 프로파일 목표 (모터에 주는 값) · 그 속도 — tick 에서만
  bool profiled_ = false;                            // 처음 물리 tick 에 잰 관절로 시작했나
  std::atomic<bool> gripping_{false};
};

}  // namespace srf_simulator::robots::robotis
