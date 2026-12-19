#pragma once
// 시뮬 하드웨어가 시뮬레이터 로봇에 붙는 자리 — 관절 팔 (마지막 관절이 그리퍼일 수 있다).
//   시뮬 로봇이 구현하고, 모터 보드 시뮬 (예: opencr-srf) 이 실기 인터페이스로 내보낸다 — 힘 → 전류 같은 모터 특성은 보드 시뮬이 정한다.
#include <vector>

namespace srf_simulator::mounts {

struct ArmState {
  std::vector<double> position;  // rad (그리퍼는 m)
  std::vector<double> velocity;  // rad/s (m/s)
  std::vector<double> effort;    // 관절이 내는 힘 (N·m, 그리퍼 N)
  bool gripping = false;         // 그리퍼가 물체를 물고 있다 (양쪽 손가락이 같은 물체에 닿음)
  double grip_force_limit = 0.0; // 그리퍼가 낼 수 있는 가장 큰 힘 (N) — 보드 시뮬이 "누르고 있다" 를 가늠할 때
};

class ArmMount {
 public:
  virtual ~ArmMount() = default;
  // 제어기 (모터 보드) 가 주는 관절 명령 (목표 각 · 그리퍼 벌림). 로봇이 한계 안으로 자른다
  virtual void set_arm_command(const std::vector<double>& target) = 0;
  [[nodiscard]] virtual ArmState arm_state() const = 0;
};

}  // namespace srf_simulator::mounts
