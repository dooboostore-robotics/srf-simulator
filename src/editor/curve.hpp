#pragma once
// 키에서 다음 키까지의 속도 곡선을 고르는 작은 창. 가로 = 시간, 세로 = 간 만큼. 두 점을 끌면 내 곡선이 된다
#include <QTimer>
#include <QWidget>

#include <array>
#include <optional>
#include <string>

class QLabel;

namespace srf_simulator::editor {

// 곡선의 모습 (단추 · 타임라인의 줄): box 안에 0 → 1 로
void draw_curve(QPainter& painter, const QRectF& box, const std::string& timing_function);

class Curve : public QWidget {
  Q_OBJECT

 public:
  explicit Curve(QWidget* parent);
  void open(const QPoint& at, const QString& title, const std::string& timing_function);

 signals:
  void picked(const QString& timing_function, bool dragging);
  void everywhere();  // 모든 키에 이 곡선을
  void closed();

 private:
  bool eventFilter(QObject* watched, QEvent* event) override;
  void hideEvent(QHideEvent* event) override;
  void paint();
  void choose(const std::string& name, bool dragging);
  [[nodiscard]] QPointF place(double x, double y) const;  // 곡선의 자리 → 그림의 자리

  std::string now_ = "ease";
  std::optional<std::size_t> pulled_;  // 끄는 점 (0, 1)
  double clock_ = 0.0;                 // 공이 도는 시간 (0 – 1)
  QTimer beat_;
  QLabel* title_;
  QWidget* canvas_;
};

}  // namespace srf_simulator::editor
