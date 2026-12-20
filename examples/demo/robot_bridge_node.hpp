#pragma once

#include <string>

#include "srf_engine/node.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_waffle_pi/turtlebot3_waffle_pi.hpp"
#include "srf_engine/time/timer.hpp"

namespace srf_simulator {

// 시뮬레이션 로봇과 srf 토픽을 잇는 접착제 노드 (실제 로봇의 하드웨어 드라이버 자리).
// cmd_vel -> robot.command, 라이다/IMU 측정 -> scan/imu, 바퀴 위치 -> joint_states.
class RobotBridgeNode final : public srf_engine::Node {
 public:
  RobotBridgeNode(srf_engine::Context& context, srf_simulator::robots::robotis::TurtleBot3WafflePi& robot);

 private:
  void publish_joint_states();

  srf_simulator::robots::robotis::TurtleBot3WafflePi& robot_;
  srf_engine::Timer joint_states_timer_;
};

}  // namespace srf_simulator
