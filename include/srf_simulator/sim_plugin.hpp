#pragma once
// 시뮬레이터 플러그인: 시뮬 하드웨어 (카메라 · 라이다 · 모터 보드 …) 를 시뮬레이터에 붙이는 자리.
//   코어 시뮬레이터는 이 인터페이스만 알고, 구현은 각자 자기 하드웨어 레포의 simulator/ 에 있다 (예: realsense-srf/simulator, lds03-srf/simulator, opencr-srf/simulator)
//   — srf-viz 의 VizPlugin · srf-engine 의 Extension 과 같은 방식. 시뮬레이터는 붙는 것이 무엇인지 모른다.
//
// 수명 (Simulator 가 부른다):
//   initialize(host, robot)  Simulator::add_plugin 때 — 붙일 로봇 (robot.mount<…>() 로 장착 자리) · host 로 월드 · 러너 · 다른 플러그인을 찾아 붙는다
//   shutdown()        Simulator 가 멈출 때 (여러 번 불러도 안전해야 한다)
// 시뮬레이션 스레드에서 할 일 (센서 샘플 · 렌더 요청) 은 로봇 장착 자리의 콜백이나 host.runner().add_listener 로 받는다.
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "srf_simulator/robot.hpp"
#include "srf_simulator/robot_slot.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator {

class SimulationRunner;
class ISimPlugin;

struct SimPluginInfo {
  std::string id;    // 예: "realsense_srf.d435"
  std::string name;  // 예: "RealSense D435 (sim)"
  std::string version = "1.0";
  std::vector<std::string> requirements;  // 예: {"CameraMount", "SceneSource"}
};

// 시뮬레이터가 플러그인에 주는 최소 API. 플러그인은 이것만 알고 Simulator 내부에는 기대지 않는다
class SimHost {
 public:
  virtual ~SimHost() = default;
  virtual World& world() = 0;
  virtual SimulationRunner& runner() = 0;
  // 시뮬레이터에 올린 로봇들 (add_robot 차례대로) — 로봇마다 몸 · App · 장착 자리 (robot_slot.hpp)
  [[nodiscard]] virtual std::vector<RobotSlot*> robots() = 0;
  RobotSlot* find_robot(const std::string& name);  // App 이름으로 (없으면 nullptr)
  // 월드가 그 인터페이스 (예: render::SceneSource) 를 구현했으면 그것, 아니면 nullptr
  template <class Interface>
  Interface* world_as() {
    return dynamic_cast<Interface*>(&world());
  }

  // 붙은 다른 플러그인 찾기 · 부르기 (붙인 차례대로). 예: 카메라 패널이 시뮬 카메라 플러그인을 찾아 영상을 받는다
  [[nodiscard]] virtual std::vector<ISimPlugin*> plugins() = 0;
  ISimPlugin* find_plugin(const std::string& id);  // info().id 가 같은 것 (없으면 nullptr)
  template <class Plugin>
  Plugin* find() {  // 그 타입 (또는 그 인터페이스를 구현한) 플러그인 중 처음 것
    for (ISimPlugin* plugin : plugins()) {
      if (auto* typed = dynamic_cast<Plugin*>(plugin)) return typed;
    }
    return nullptr;
  }
};

class ISimPlugin {
 public:
  virtual ~ISimPlugin() = default;
  [[nodiscard]] virtual SimPluginInfo info() const = 0;
  virtual void initialize(SimHost& host, RobotSlot& robot) = 0;
  virtual void shutdown() {}
};

// 편의 베이스: info() 를 구현해 두고, 플러그인은 initialize() 만 구현하면 된다
class SimPlugin : public ISimPlugin {
 public:
  explicit SimPlugin(SimPluginInfo info) : info_(std::move(info)) {}
  [[nodiscard]] SimPluginInfo info() const final { return info_; }

 private:
  SimPluginInfo info_;
};

inline RobotSlot* SimHost::find_robot(const std::string& name) {
  for (RobotSlot* slot : robots()) {
    if (slot->name() == name) return slot;
  }
  return nullptr;
}

inline ISimPlugin* SimHost::find_plugin(const std::string& id) {
  for (ISimPlugin* plugin : plugins()) {
    if (plugin->info().id == id) return plugin;
  }
  return nullptr;
}

// 플러그인 목록 (srf-viz 의 VizPluginRegistry 와 같다): id → 만드는 함수. 앱이 이름 (설정 · 명령줄) 으로 골라 붙일 때 쓴다
using SimPluginFactory = std::function<std::unique_ptr<ISimPlugin>()>;
class SimPluginRegistry {
 public:
  void add(const std::string& id, SimPluginFactory factory) { factories_[id] = std::move(factory); }
  [[nodiscard]] std::unique_ptr<ISimPlugin> create(const std::string& id) const {
    const auto found = factories_.find(id);
    return found == factories_.end() ? nullptr : found->second();
  }
  [[nodiscard]] std::vector<std::string> ids() const {
    std::vector<std::string> out;
    for (const auto& [id, factory] : factories_) out.push_back(id);
    return out;
  }

 private:
  std::map<std::string, SimPluginFactory> factories_;
};

}  // namespace srf_simulator
