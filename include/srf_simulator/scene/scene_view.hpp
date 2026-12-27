#pragma once

// 진실 화면: 로봇 카메라(D435 스텁)와 같은 3D 렌더러·같은 장면 데이터로 그린다.
// (srf 코어 SimulatorView는 로봇을 URDF 상자·원기둥으로, 물품을 원기둥으로 그려 카메라와 달라 보인다.)
//   드래그: 회전 · 오른쪽 드래그: 이동 · 휠: 줌 · W/A/S/D: 주행(cmd_vel_teleop) · Q/Z: 속도
//   F: 로봇 따라가기 · L: 라이다 · C: 전경
#include "srf_simulator/scene/scene_edit.hpp"
#include "srf_simulator/scene/sim_ui_plugin.hpp"
#include <QElapsedTimer>
#include <QImage>
#include <QMainWindow>
#include <QSet>
#include <QStackedWidget>
#include <QWidget>

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/snapshot.hpp"

class QTimer;
class QTabWidget;
class QDockWidget;
class QLabel;

namespace srf_engine {
class Node;
}

namespace srf_simulator {

class GodControl;

class SceneView final : public QWidget {
 public:
  SceneView(SharedScene& scene, SnapshotStore& snapshots, srf_engine::Node& node,
                std::string teleop_topic, QWidget* parent = nullptr);
  [[nodiscard]] static QString help_text();
  void reset_camera();

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void keyReleaseEvent(QKeyEvent* event) override;
  void focusOutEvent(QFocusEvent* event) override;

 private:
  void publish_teleop();
  [[nodiscard]] render::Camera make_camera(int width, int height) const;

  SharedScene& scene_;
  SnapshotStore& snapshots_;
  srf_engine::Node& node_;
  std::string teleop_topic_;
  std::vector<render::Instance> instances_;
  render::Frame frame_;
  render::Lighting lighting_;

  double yaw_ = 0.35;     // 카메라가 대상을 보는 방위 (라디안, 0 = 로봇 뒤에서 +x를 본다)
  double pitch_ = 0.55;   // 내려다보는 각
  double distance_ = 2.6;
  render::Vec3 target_{0, 0, 0.15};
  bool follow_ = true;
  bool show_scan_ = true;
  QPoint last_mouse_;
  SceneEditor editor_;  // Ctrl+드래그로 장면 편집
  bool orbiting_ = false;
  bool panning_ = false;
  QSet<int> keys_;
  double teleop_scale_ = 1.0;
  double last_linear_ = 0.0;
  double last_angular_ = 0.0;
  QTimer* teleop_timer_ = nullptr;
  QElapsedTimer fps_clock_;
  int frames_ = 0;
  double fps_ = 0.0;
  double render_ms_ = 0.0;
};

// 진실 화면 + 오른쪽 탭 (붙은 화면 플러그인마다 탭 — 붙은 것이 없으면 메인 화면만). 화면 플러그인의 호스트 (sim_ui_plugin.hpp)
class SceneWindow final : public QMainWindow, public SimWindowHost {
 public:
  SceneWindow(SharedScene& scene, SnapshotStore& snapshots, srf_engine::Node& node,
                  std::string teleop_topic, QWidget* camera_view = nullptr,
                  std::function<void(double)> set_speed = {}, double initial_speed = 1.0);
  ~SceneWindow() override;
  [[nodiscard]] QWidget& view() { return *canvas_; }

  // 시뮬레이터 호스트를 알려 둔다 (화면 플러그인이 시뮬레이션 쪽 플러그인을 찾게)
  //   로봇이 여럿이면 위쪽 메뉴에 로봇 고르기가 생긴다: 고른 로봇을 따라가고 (F), 그 라이다를 그리고 (L), 키보드 조종은 그 로봇 App 으로 낸다
  void set_simulation(SimHost* host);
  void select_robot(int index);  // host 의 robots() 순번
  // 화면 플러그인을 붙인다: 곧바로 initialize(*this). 소유하지 않는다 (창보다 오래 살아야 한다)
  void add_plugin(ISimUiPlugin& plugin);

  // SimWindowHost
  QMainWindow& window() override { return *this; }
  QWidget& scene_view() override { return *canvas_; }
  SharedScene& scene() override { return scene_; }
  SnapshotStore& snapshots() override { return *snapshots_; }
  srf_engine::Node& node() override { return node_; }
  SimHost* simulation() override { return simulation_; }
  void add_tab(QWidget* tab, const QString& title, bool make_current = false, RobotSlot* robot = nullptr) override;
  void show_tab(QWidget* tab) override;
  void add_dock(QDockWidget* dock, Qt::DockWidgetArea area) override;
  [[nodiscard]] std::vector<ISimUiPlugin*> plugins() override { return ui_plugins_; }

 private:
  void apply_speed(double speed);
  void toggle_pause();
  void update_stats();
  [[nodiscard]] QString speed_text() const;

  SharedScene& scene_;
  srf_engine::Node& node_;
  SimHost* simulation_ = nullptr;
  std::string teleop_topic_;
  std::vector<std::unique_ptr<srf_engine::Node>> teleop_nodes_;  // 로봇마다 그 App 에 낸 조종 노드
  RobotSlot* selected_robot_ = nullptr;                          // 위쪽 메뉴에서 고른 로봇
  std::vector<std::pair<QWidget*, RobotSlot*>> tab_robots_;      // 탭 (스크롤 감싸개) → 그 탭의 로봇 (nullptr = 공용)
  void update_tab_visibility();
  std::vector<ISimUiPlugin*> ui_plugins_;
  QTabWidget* tabs_ = nullptr;
  QWidget* canvas_ = nullptr;
  QWidget* camera_view_ = nullptr;
  QStackedWidget* stack_ = nullptr;
  std::function<void(double)> set_speed_;
  double speed_ = 1.0;
  double last_speed_ = 1.0;
  QLabel* speed_label_ = nullptr;
  QLabel* stats_label_ = nullptr;
  SnapshotStore* snapshots_ = nullptr;
  GodControl* god_ = nullptr;
  QElapsedTimer stats_clock_;
  double stats_time_ = 0.0;
};

}  // namespace srf_simulator
