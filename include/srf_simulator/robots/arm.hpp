#pragma once

#include <array>
#include <vector>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "srf_simulator/config/robot_config.hpp"
#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator::robots {

class ArmCollision;

// 로봇 몸에 달린 팔 (관절 여럿 + 있으면 두 손가락 그리퍼). 관절 이름 · 모터 · 빠르기 · 손가락은 ArmConfig (data/robots/<이름>.yaml 의 arm), 한계는 URDF
//   - 3D 물리: 관절마다 위치 모터 — 실기 펌웨어처럼 사다리꼴 프로파일 (최대 속도 · 가속) 로 간 목표를 준다.
//     손가락 둘 = 위치 모터 + 힘 한도 (닫다가 물체에 닿으면 그 폭에서 멈춘다). 두 손가락이 다 닿은 물체 = 쥔 물체
//   - 물리 없는 월드: 명령한 곳에 그대로 있다
//   - srdf 가 있으면 팔이 제 몸에 새로 닿는 자세로는 가지 않는다 (실기 서보처럼 닿은 관절만 멈춘다 — ArmCollision)
// 명령은 둘 중 하나가 쥔다: 수동 (조종 패널 — 정해진 빠르기로 목표를 따라간다) · 컨트롤러 (모터 보드 시뮬 / MoveIt — 목표 그대로)
class Arm {
 public:
  using Joints = std::vector<double>;  // 관절 (rad, 적힌 차례), 그리퍼가 있으면 끝에 한 칸 (m, 한쪽 손가락이 벌어진 거리)

  // urdf_path: 이 팔을 단 로봇 전체의 몸. trunk = 몸통의 link (상판에 실린 물체를 알아본다)
  Arm(const ArmConfig& config, const std::string& urdf_path, std::string trunk, const Packages& packages = {});
  ~Arm();

  [[nodiscard]] const ArmConfig& config() const { return config_; }
  [[nodiscard]] std::size_t joint_count() const { return config_.joints.size(); }     // 그리퍼 빼고
  [[nodiscard]] const std::vector<std::string>& names() const { return names_; }     // 관절 + 왼 손가락의 관절: Joints 의 칸마다
  [[nodiscard]] const Joints& lower() const { return lower_; }                       // URDF 의 한계
  [[nodiscard]] const Joints& upper() const { return upper_; }

  // 물리 몸을 붙일 때 (단 로봇이 부른다): 로봇 spec 의 손가락 · 그리퍼 한계를 손보고, 월드 spec 에 모터를 더한다
  void prepare_body(mjSpec* robot);
  void add_grip_bodies(Physics& physics) const;  // 두 손가락을 그리퍼 패드로 알린다 (ObjectPhysics::grip_friction)
  void add_motors(mjSpec* world);
  // 이 팔을 단 로봇의 물리 이름 앞머리 (그 로봇이 붙인 뒤 부른다 — 몸 · 관절 · 모터 이름을 찾을 때 붙인다)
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
  void set_torque(std::size_t joint, bool enabled);  // 관절 하나만
  [[nodiscard]] mounts::ArmState state() const;
  void add_joint_positions(std::map<std::string, double>& joints) const;  // 팔 관절 · 두 손가락 (잰 값)
  [[nodiscard]] bool holding() const { return gripping_.load(); }
  [[nodiscard]] std::array<double, 3> tcp_world(const Physics* physics) const;  // 손끝 (config().tool) 의 월드 위치
  void start_at(const std::vector<std::optional<double>>& joints);  // 그 관절을 놓은 자리에서 지키게 한다 (몸을 놓는 것은 부르는 쪽)
  void release_all();
  [[nodiscard]] std::string blocked_by() const;  // 마지막 tick 에서 팔을 막은 충돌 ("link5↔camera_link, ...")

 private:
  std::string name_prefix_;  // 물리 이름 앞머리 (단 로봇이 준다, 비면 그대로)
  [[nodiscard]] Joints full(const Joints& joints) const;  // 모자라는 칸은 NaN 으로
  [[nodiscard]] std::map<std::string, double> named(const Joints& q) const;
  void step_towards(Joints& position, const Joints& target, double dt) const;
  void move(Joints& position, const Joints& next);  // position → next, 새로 닿는 자세는 건너뛴다 (mutex_ 잡은 채로)

  ArmConfig config_;
  std::string trunk_;
  std::vector<std::string> names_;
  std::string right_joint_;  // 오른 손가락의 관절
  Joints lower_, upper_;
  std::unique_ptr<ArmCollision> collision_;
  mutable std::mutex mutex_;
  std::string blocked_by_;
  bool manual_ = true;
  std::vector<bool> torque_;  // 관절마다 (names_ 차례)
  Joints manual_position_, manual_target_;
  Joints controller_position_, controller_target_;
  Joints measured_;                                  // 물리에서 잰 관절 (명령 아님)
  Joints velocity_;                                  // 마지막 step 관절 속도 (rad/s, 그리퍼 m/s)
  Joints effort_;                                    // 모터가 낸 힘 (N·m, 그리퍼 N)
  std::vector<double> profile_q_, profile_v_;        // 관절마다 프로파일 목표 (모터에 주는 값) · 그 속도 — tick 에서만
  bool profiled_ = false;                            // 처음 물리 tick 에 잰 관절로 시작했나
  std::atomic<bool> gripping_{false};
};

}  // namespace srf_simulator::robots
