#pragma once
// 진실 화면 창 (SceneWindow) 의 플러그인: 시뮬 하드웨어의 화면 부분 (카메라 영상 · 팔 조종 · 상태 …) 을 창 오른쪽 탭으로 붙인다.
//   srf-viz 의 VizPlugin 과 같은 방식 — 창은 이 인터페이스만 알고, 구현은 각자 자기 레포 (예: realsense-srf/simulator 의 Qt 부분) 에 있다.
//   시뮬레이션 쪽 플러그인 (sim_plugin.hpp) 과 짝을 이룬다: 화면 플러그인은 host.simulation() 으로 그 짝을 찾아 데이터를 받는다.
//
// 수명 (SceneWindow 가 부른다): initialize(host) — SceneWindow::add_plugin 때 · shutdown() — 창이 닫힐 때
#include <QString>
#include <Qt>

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "srf_simulator/sim_plugin.hpp"

class QDockWidget;
class QMainWindow;
class QWidget;

namespace srf_engine {
class Node;
}

namespace srf_simulator {

struct SharedScene;
class SnapshotStore;
class ISimUiPlugin;

// 창이 화면 플러그인에 주는 최소 API
class SimWindowHost {
 public:
  virtual ~SimWindowHost() = default;
  virtual QMainWindow& window() = 0;
  virtual QWidget& scene_view() = 0;          // 메인 진실 화면
  virtual SharedScene& scene() = 0;           // 화면이 그리는 장면 (라벨 등을 더할 수 있다)
  virtual SnapshotStore& snapshots() = 0;
  virtual srf_engine::Node& node() = 0;       // 창의 노드 (토픽 발행 · 구독)
  virtual SimHost* simulation() = 0;          // 시뮬레이터 호스트 (시뮬레이션 쪽 플러그인 찾기 — 없으면 nullptr)
  // 오른쪽 탭에 넣는다 (title = 탭 이름). make_current 면 그 탭을 연다
  // robot = 그 탭이 보여 주는 로봇 (그 로봇에 단 하드웨어의 탭 — 카메라 · 팔 …). 여러 로봇이면 창 위쪽 메뉴에서 고른 로봇의 탭만 보인다.
  //   nullptr = 공용 탭 (늘 보인다)
  virtual void add_tab(QWidget* tab, const QString& title, bool make_current = false, RobotSlot* robot = nullptr) = 0;
  virtual void show_tab(QWidget* tab) = 0;
  virtual void add_dock(QDockWidget* dock, Qt::DockWidgetArea area) = 0;

  // 붙은 다른 화면 플러그인 찾기 · 부르기
  [[nodiscard]] virtual std::vector<ISimUiPlugin*> plugins() = 0;
  ISimUiPlugin* find_plugin(const std::string& id);
  template <class Plugin>
  Plugin* find() {
    for (ISimUiPlugin* plugin : plugins()) {
      if (auto* typed = dynamic_cast<Plugin*>(plugin)) return typed;
    }
    return nullptr;
  }
};

class ISimUiPlugin {
 public:
  virtual ~ISimUiPlugin() = default;
  [[nodiscard]] virtual SimPluginInfo info() const = 0;
  virtual void initialize(SimWindowHost& host) = 0;
  virtual void shutdown() {}
};

// 편의 베이스: info() 를 구현해 두고, 플러그인은 initialize() 만 구현하면 된다
class SimUiPlugin : public ISimUiPlugin {
 public:
  explicit SimUiPlugin(SimPluginInfo info) : info_(std::move(info)) {}
  [[nodiscard]] SimPluginInfo info() const final { return info_; }

 private:
  SimPluginInfo info_;
};

inline ISimUiPlugin* SimWindowHost::find_plugin(const std::string& id) {
  for (ISimUiPlugin* plugin : plugins()) {
    if (plugin->info().id == id) return plugin;
  }
  return nullptr;
}

}  // namespace srf_simulator
