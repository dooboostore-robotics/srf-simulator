#pragma once

#include <QMainWindow>
#include <QString>

#include <string>
#include <vector>

#include "srf_simulator/snapshot.hpp"
#include "srf_simulator/view/simulator_view.hpp"
#include "srf_simulator/world.hpp"

class QSplitter;
class QTimer;
class QVBoxLayout;

namespace srf_engine {
class Node;
}

namespace srf_simulator {

// 진실 화면 (SimulatorView) 을 담는 창. 옆에 패널을 붙일 수 있다.
class SimulatorWindow final : public QMainWindow {
  Q_OBJECT

 public:
  SimulatorWindow(std::vector<Wall> walls, SnapshotStore& store, srf_engine::Node& node, std::string teleop_topic = "cmd_vel",
                  std::vector<QWidget*> side_panels = {}, QWidget* parent = nullptr);
  ~SimulatorWindow() override;

  [[nodiscard]] SimulatorView& view() { return *view_; }
  void add_side_panel(QWidget* panel);
  [[nodiscard]] bool save_screenshot(const QString& path);

 private:
  SimulatorView* view_ = nullptr;
  QSplitter* splitter_ = nullptr;
  QWidget* panel_container_ = nullptr;
  QVBoxLayout* panel_layout_ = nullptr;
  QTimer* timer_ = nullptr;
};

}  // namespace srf_simulator
