#pragma once

#include <array>
#include <map>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator {

// 시뮬레이션 로봇이 스냅샷/화면에 제공하는 상태. 로봇 모델은 WorldObject를
// 상속하고 이 상태를 구현한 뒤, 월드와 함께 Simulator에 주입한다.
struct RobotState {
  srf_engine::msgs::Twist command;
  std::map<std::string, double> joints;
  std::vector<float> scan_ranges;  // 진실 라이다 (잡음 없음)
  srf_engine::msgs::Pose2D scan_pose;
  std::vector<RobotVisual> visuals;
};

// 눌린 바퀴 (DriveConfig::tire)
struct Tire {
  double load = 0.0;        // N: 이 바퀴가 받는 무게
  double deflection = 0.0;  // m: 눌린 깊이
  double pressure = 0.0;    // Pa: 바닥에 닿은 면의 평균
  double radius = 0.0;      // m: 안 눌린 반지름
  double width = 0.0;       // m
  double shrunk = 0.0;      // m: 구르는 반지름이 준 만큼
  std::array<double, 3> axis{};  // 구르는 축 (link 좌표)
};

class SimulatorRobot : public WorldObject {
 public:
  [[nodiscard]] virtual RobotState state() const = 0;
  [[nodiscard]] virtual std::map<std::string, Tire> tires() const { return {}; }  // link → 지금
  // 옆걸음 · 오르내림도 하는 로봇 (드론): 진실 화면의 조종 키가 늘어난다 (U/O 옆 · I/K 위아래 → cmd_vel linear.y · z)
  [[nodiscard]] virtual bool holonomic() const { return false; }

  // 설정 (config/robot_config.hpp): 월드가 만든 뒤 한 번, 도는 중에 바뀔 때마다. 여기서는 자리만 바꾼다. 이 클래스가 모르는 칸이면 std::runtime_error
  virtual bool apply(const RobotConfig& config);  // true = 다음 걸음에 물리 모델을 다시 만든다
  [[nodiscard]] virtual RobotConfig config() const;

 protected:
  SimulatorRobot() = default;
  explicit SimulatorRobot(const RobotConfig& config);  // 이름 · 자리 · 설정을 기억한다
  void take(const RobotConfig& config);       // 바뀐 설정을 기억하고 그 자리로 옮긴다
  RobotConfig config_;
};

}  // namespace srf_simulator
