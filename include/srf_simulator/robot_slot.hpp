#pragma once
// 시뮬레이터에 올린 로봇 하나 = 로봇 몸 (SimulatorRobot) + 그 로봇의 앱 (srf_engine::App — 이름 · 포트 · 노드).
//   실기 플릿처럼 로봇마다 App 이 하나씩 있고, 시뮬레이터가 둘을 묶는다 (Simulator::add_robot):
//   그 App 의 시계가 시뮬레이션 시계를 따르고, 그 로봇에 단 하드웨어 플러그인이 그 App 의 드라이버 노드에 장치로 들어간다.
#include <string>

#include "srf_engine/context.hpp"
#include "srf_simulator/robot.hpp"

namespace srf_engine {
class App;
}

namespace srf_simulator {

class RobotSlot {
 public:
  RobotSlot(SimulatorRobot& robot, srf_engine::Context& context, srf_engine::App* app) : robot_(robot), context_(context), app_(app) {}

  [[nodiscard]] const std::string& name() const { return context_.name(); }  // = App 이름 (로봇 이름)
  [[nodiscard]] SimulatorRobot& robot() { return robot_; }
  [[nodiscard]] const SimulatorRobot& robot() const { return robot_; }
  [[nodiscard]] srf_engine::Context& context() { return context_; }
  [[nodiscard]] srf_engine::App* app() { return app_; }  // 로봇 하나짜리 생성자 (Context 만 받은 것) 면 nullptr

  // 이 로봇의 장착 자리 (mounts::LidarMount · DriveMount · ArmMount · CameraMount …): 로봇이 구현했으면 그것, 아니면 nullptr
  template <class Mount>
  Mount* mount() {
    return dynamic_cast<Mount*>(&robot_);
  }

 private:
  SimulatorRobot& robot_;
  srf_engine::Context& context_;
  srf_engine::App* app_;
};

}  // namespace srf_simulator
