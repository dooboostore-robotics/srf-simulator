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

class SimulatorRobot : public WorldObject {
 public:
  [[nodiscard]] virtual RobotState state() const = 0;
  // 옆걸음 · 오르내림도 하는 로봇 (드론): 진실 화면의 조종 키가 늘어난다 (U/O 옆 · I/K 위아래 → cmd_vel linear.y · z)
  [[nodiscard]] virtual bool holonomic() const { return false; }

  // 설정 (config/object_config.hpp 의 urdf). 여기서는 자리만 바꾼다
  virtual bool apply(const ObjectConfig& config);  // true = 다음 걸음에 물리 모델을 다시 만든다
  // 로봇으로서의 설정 (config/robot_config.hpp): 월드가 만든 뒤 한 번, 도는 중에 바뀔 때마다. 이 클래스가 모르는 칸이면 std::runtime_error
  virtual void apply(const RobotConfig& config);
  [[nodiscard]] virtual ObjectConfig config() const;

 protected:
  void configure(const ObjectConfig& config);  // 만들 때: 이름 · 자리 · 설정을 기억한다
  ObjectConfig config_;
};

}  // namespace srf_simulator
