#pragma once

// 시뮬레이터 코어 런타임: 호출자가 만든 월드와 로봇들을 고정 주기로 돌리고,
// 화면이 읽을 스냅샷만 만든다. ROS 브리지/지도/URDF는 호출자(앱)가 소유한다.
//   로봇마다 App (srf_engine::App) 이 하나씩 — add_robot(robot, app) 이 묶는다 (robot_slot.hpp). 월드 · 물리 · 시계는 하나

#include <memory>
#include <vector>

#include "srf_simulator/robot.hpp"
#include "srf_simulator/robot_slot.hpp"
#include "srf_simulator/sim_plugin.hpp"
#include "srf_simulator/snapshot.hpp"
#include "srf_simulator/world.hpp"

namespace srf_engine {
class App;
class Context;
}

namespace srf_simulator {

class SimulationRunner;

struct SimulatorOptions {
  double step_hz = 100.0;
};

class Simulator {
 public:
  // 여러 로봇: 월드만 주고 add_robot 으로 로봇마다 App 을 묶는다
  explicit Simulator(World& world, SimulatorOptions options = {});
  // 로봇 하나: 그 로봇을 context 의 앱에 묶은 것과 같다
  Simulator(srf_engine::Context& context, World& world, SimulatorRobot& robot,
            SimulatorOptions options = {});
  ~Simulator();

  Simulator(const Simulator&) = delete;
  Simulator& operator=(const Simulator&) = delete;

  void start();
  void stop();

  // 로봇 ↔ App 묶기: 그 App 의 시계가 시뮬레이션 시계를 따르고, 스냅샷 · 진실 화면 · 플러그인이 이 로봇을 안다. 로봇은 먼저 World::add 로 넣는다.
  //   App 은 앱이 가지고 Simulator 보다 오래 살아야 한다. 돌리기 (start) 전에 부른다
  RobotSlot& add_robot(SimulatorRobot& robot, srf_engine::App& app);
  [[nodiscard]] std::vector<RobotSlot*> robots();

  [[nodiscard]] World& world();
  [[nodiscard]] SimulatorRobot& robot();  // 첫 로봇 (로봇 하나짜리 앱)
  [[nodiscard]] SimulationRunner& runner();
  [[nodiscard]] SnapshotStore& snapshots();
  [[nodiscard]] const SnapshotStore& snapshots() const;

  // 시뮬 하드웨어 플러그인을 붙인다 (sim_plugin.hpp). 곧바로 initialize(host) 를 부르고, stop() · 소멸 때 shutdown() 한다.
  //   플러그인을 소유하지 않는다 — 그 플러그인은 앱 (드라이버 노드가 장치로 쓰는 쪽) 이 가지고, Simulator 보다 오래 살아야 한다
  //   robot = 그 하드웨어를 단 로봇. 로봇 하나짜리 앱은 robot 을 빼면 그 로봇에 단다
  void add_plugin(ISimPlugin& plugin, RobotSlot& robot);
  void add_plugin(ISimPlugin& plugin);
  // 플러그인이 받는 것과 같은 호스트 (화면 플러그인 · 앱이 붙은 플러그인을 찾을 때)
  [[nodiscard]] SimHost& host();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace srf_simulator
