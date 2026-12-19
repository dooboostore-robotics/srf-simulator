#include "srf_simulator/window/simulator_window.hpp"

#include <QSplitter>
#include <QStatusBar>
#include <QTimer>
#include <QVBoxLayout>

namespace srf_simulator {

SimulatorWindow::SimulatorWindow(std::vector<Wall> walls, SnapshotStore& store, srf_engine::Node& node, std::string teleop_topic,
                                 std::vector<QWidget*> side_panels, QWidget* parent)
    : QMainWindow(parent) {
  setWindowTitle("srf sim (truth)");
  resize(side_panels.empty() ? 760 : 1040, 860);
  splitter_ = new QSplitter(Qt::Horizontal, this);
  view_ = new SimulatorView(std::move(walls), store, node, std::move(teleop_topic), splitter_);
  splitter_->addWidget(view_);
  setCentralWidget(splitter_);
  for (auto* panel : side_panels) add_side_panel(panel);
  statusBar()->showMessage(view_->help_text());
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, view_, QOverload<>::of(&QWidget::update));
  timer_->start(16);  // ~60 fps (CPU 렌더링이면 그리는 시간이 더 길어 알아서 늦어진다)
}

SimulatorWindow::~SimulatorWindow() {
  if (timer_ != nullptr) timer_->stop();
}

void SimulatorWindow::add_side_panel(QWidget* panel) {
  if (panel == nullptr || splitter_ == nullptr) return;
  if (panel_container_ == nullptr) {
    panel_container_ = new QWidget(splitter_);
    panel_layout_ = new QVBoxLayout(panel_container_);
    panel_layout_->setContentsMargins(0, 0, 0, 0);
    panel_layout_->setSpacing(0);
    splitter_->addWidget(panel_container_);
    splitter_->setStretchFactor(0, 1);
    splitter_->setStretchFactor(1, 0);
    resize(1040, 860);
  }
  panel_layout_->addWidget(panel);
}

bool SimulatorWindow::save_screenshot(const QString& path) {
  view_->update();
  return view_->gpu_rendering() ? view_->grab_frame().save(path) : grab().save(path);
}

}  // namespace srf_simulator
