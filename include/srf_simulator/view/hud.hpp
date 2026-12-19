#pragma once

#include <QElapsedTimer>
#include <QWidget>

#include <functional>

#include "srf_simulator/snapshot.hpp"

class QPainter;

namespace srf_simulator {

struct HudState {
  double fps = 0.0;
  bool follow = true;
  bool show_scan = true;
  double teleop_scale = 1.0;
  const char* ceiling = "auto";  // 천장 보이기 (T 키)
};

void draw_hud(QPainter& painter, const SimulatorSnapshot& snapshot, const HudState& state);
void draw_waiting(QPainter& painter);

// 초당 그려 낸 프레임 수
class FpsCounter {
 public:
  FpsCounter() { clock_.start(); }
  void tick();
  [[nodiscard]] double fps() const { return fps_; }

 private:
  QElapsedTimer clock_;
  int frames_ = 0;
  double fps_ = 0.0;
};

// GPU 면 위에 얹는 투명 위젯: 글씨는 QPainter 로 그린다 (입력은 아래 뷰가 받는다)
class HudOverlay final : public QWidget {
 public:
  HudOverlay(std::function<void(QPainter&)> paint, QWidget* parent);

 protected:
  void paintEvent(QPaintEvent* event) override;

 private:
  std::function<void(QPainter&)> paint_;
};

}  // namespace srf_simulator
