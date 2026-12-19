#pragma once

#include <QImage>
#include <QPoint>
#include <QString>
#include <QWidget>

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "srf_simulator/snapshot.hpp"
#include "srf_simulator/view/hud.hpp"
#include "srf_simulator/view/object_drag.hpp"
#include "srf_simulator/view/orbit_camera.hpp"
#include "srf_simulator/view/render/cpu_renderer.hpp"
#include "srf_simulator/view/scene.hpp"
#include "srf_simulator/view/teleop.hpp"
#include "srf_simulator/world.hpp"

class QKeyEvent;
class QMouseEvent;
class QResizeEvent;
class QTimer;
class QWheelEvent;

namespace srf_engine {
class Node;
}

namespace srf_simulator {

class GpuRenderer;

// "진실" 화면: 월드/로봇의 실제 상태와 잡음 없는 라이다를 그린다.
// 이 클래스는 입력을 각 부품에 이어 주고 렌더러 (GPU 우선, 안 되면 CPU) 를 고를 뿐이다:
//   OrbitCamera 시점 · Scene 그릴 면 · KeyboardTeleop 키 → cmd_vel · ObjectDrag Alt+드래그 · CpuRenderer/GpuRenderer 그리기 · Hud 글씨
class SimulatorView final : public QWidget {
  Q_OBJECT

 public:
  SimulatorView(std::vector<Wall> walls, SnapshotStore& store, srf_engine::Node& node, std::string teleop_topic = "cmd_vel",
                QWidget* parent = nullptr);
  ~SimulatorView() override;

  void reset_camera();
  void set_camera_distance(double distance);
  void set_camera_view(double yaw, double pitch, double distance);
  void set_follow(bool follow);
  // Alt+드래그로 퍽을 옮길 때 부른다. (world object id, x, y, z)
  void set_move_object_handler(std::function<void(int, double, double, double, double)> handler);
  [[nodiscard]] bool follow() const { return camera_.following(); }
  [[nodiscard]] QString help_text() const;

  [[nodiscard]] bool gpu_rendering() const { return gpu_ != nullptr; }
  [[nodiscard]] QImage grab_frame();  // 화면 그대로 (GPU 면 + HUD 합성). 스크린샷용

 protected:
  void paintEvent(QPaintEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void keyReleaseEvent(QKeyEvent* event) override;
  void focusOutEvent(QFocusEvent* event) override;

 private:
  void use_cpu_renderer();
  void paint_hud(QPainter& painter);
  [[nodiscard]] HudState hud_state() const;

  SnapshotStore& store_;
  OrbitCamera camera_;
  Scene scene_;
  KeyboardTeleop teleop_;
  ObjectDrag drag_;
  CpuRenderer cpu_renderer_;
  std::unique_ptr<GpuRenderer> gpu_;  // 있으면 GPU 로 그린다, 없으면 paintEvent 가 CPU 로 그린다
  QWidget* overlay_ = nullptr;        // GPU 면 위의 투명한 HUD
  FpsCounter fps_;
  QTimer* teleop_timer_ = nullptr;
  QPoint last_mouse_;
  bool orbiting_ = false;
  bool panning_ = false;
  bool show_scan_ = true;
  CeilingMode ceiling_mode_ = CeilingMode::Auto;
};

}  // namespace srf_simulator
