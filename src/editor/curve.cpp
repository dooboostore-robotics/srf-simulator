#include "curve.hpp"

#include <QGridLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QScreen>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "srf_engine/util/i18n/text.hpp"
#include "srf_simulator/config/object_config.hpp"

namespace srf_simulator::editor {

namespace i18n = srf_engine::i18n;

namespace {
constexpr double kLow = -0.6, kHigh = 1.75;  // 보이는 세로: 넘었다 돌아오는 곡선까지
const QColor kLine(255, 214, 60), kArm(120, 170, 255);
struct Ready {
  const char *name, *label;
};
const Ready kReady[] = {{"linear", i18n::tr_later("srf-simulator.editor.curve_even")},
                        {"ease-in-out", i18n::tr_later("srf-simulator.editor.curve_soft")},
                        {"ease-in", i18n::tr_later("srf-simulator.editor.curve_slow_start")},
                        {"ease-out", i18n::tr_later("srf-simulator.editor.curve_slow_end")},
                        {"cubic-bezier(0.34, 1.56, 0.64, 1)", i18n::tr_later("srf-simulator.editor.curve_over")},
                        {"cubic-bezier(0.36, 0, 0.66, -0.56)", i18n::tr_later("srf-simulator.editor.curve_back")},
                        {"cubic-bezier(0.68, -0.6, 0.32, 1.6)", i18n::tr_later("srf-simulator.editor.curve_both")},
                        {"step-end", i18n::tr_later("srf-simulator.editor.curve_step")}};
}  // namespace

void draw_curve(QPainter& painter, const QRectF& box, const std::string& name) {
  if (!AnimationConfig::eased(name, 0.0)) return;
  const auto at = [&](double x, double y) { return QPointF(box.left() + x * box.width(), box.bottom() - y * box.height()); };
  QPainterPath path(at(0.0, 0.0));
  if (name == "step-end") path.lineTo(at(1.0, 0.0)), path.lineTo(at(1.0, 1.0));
  else for (int i = 1; i <= 40; ++i) path.lineTo(at(i / 40.0, *AnimationConfig::eased(name, i / 40.0)));
  painter.setBrush(Qt::NoBrush);
  painter.drawPath(path);
}

Curve::Curve(QWidget* parent) : QWidget(parent, Qt::Popup) {
  setObjectName("curve");
  setAttribute(Qt::WA_StyledBackground);
  setStyleSheet("QWidget#curve { background: #2b2d31; border: 1px solid #55585f; }");
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(12, 10, 12, 12), column->setSpacing(8);
  title_ = new QLabel;
  title_->setStyleSheet("font-weight: 600;");
  canvas_ = new QWidget;
  canvas_->setObjectName("curve_canvas"), canvas_->setFixedSize(300, 230), canvas_->setMouseTracking(true), canvas_->installEventFilter(this);
  auto* hint = new QLabel(i18n::tr("srf-simulator.editor.curve_hint"));
  hint->setStyleSheet("color: #9a9ea8;"), hint->setWordWrap(true);
  auto* grid = new QGridLayout;
  grid->setSpacing(4);
  int n = 0;
  for (const Ready& one : kReady) {
    QPixmap picture(56, 44);
    picture.setDevicePixelRatio(2.0), picture.fill(Qt::transparent);
    QPainter painter(&picture);
    painter.setRenderHint(QPainter::Antialiasing), painter.setPen(QPen(kLine, 1.6));
    draw_curve(painter, QRectF(4.0, 6.0, 20.0, 10.0), one.name);
    painter.end();
    auto* button = new QToolButton;
    button->setObjectName(QString("curve_") + QString::number(n));
    button->setIcon(QIcon(picture)), button->setIconSize({28, 22}), button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    button->setText(i18n::tr(one.label)), button->setFixedSize(72, 46), button->setFocusPolicy(Qt::NoFocus);
    connect(button, &QToolButton::clicked, this, [this, name = one.name] { choose(name, false); });
    grid->addWidget(button, n / 4, n % 4), ++n;
  }
  auto* all = new QPushButton(i18n::tr("srf-simulator.editor.curve_everywhere"));
  all->setObjectName("curve_all"), all->setFocusPolicy(Qt::NoFocus);
  connect(all, &QPushButton::clicked, this, [this] { emit everywhere(); });
  column->addWidget(title_), column->addLayout(grid), column->addWidget(canvas_, 0, Qt::AlignHCenter), column->addWidget(hint), column->addWidget(all);
  connect(&beat_, &QTimer::timeout, this, [this] {  // 1.2 초에 가고 0.4 초 쉰다
    clock_ = std::fmod(clock_ + 0.03 / 1.6, 1.0);
    canvas_->update();
  });
}

void Curve::open(const QPoint& at, const QString& title, const std::string& name) {
  title_->setText(title);
  now_ = name, pulled_.reset(), clock_ = 0.0;
  adjustSize();
  const QRect room = screen()->availableGeometry();
  move(std::clamp(at.x() - width() / 2, room.left(), std::max(room.left(), room.right() - width())), std::clamp(at.y() - height() - 14, room.top(), std::max(room.top(), room.bottom() - height())));
  show();
  beat_.start(30);
}

void Curve::hideEvent(QHideEvent* event) {
  beat_.stop();
  QWidget::hideEvent(event);
  emit closed();
}

void Curve::choose(const std::string& name, bool dragging) {
  now_ = name;
  canvas_->update();
  emit picked(QString::fromStdString(name), dragging);
}

QPointF Curve::place(double x, double y) const {
  const double side = 14.0, w = canvas_->width() - 2.0 * side - 26.0, h = canvas_->height();  // 오른쪽 26 = 공이 오르내리는 자리
  return {side + x * w, h * (kHigh - y) / (kHigh - kLow)};
}

bool Curve::eventFilter(QObject* watched, QEvent* event) {
  if (watched != canvas_) return QWidget::eventFilter(watched, event);
  if (event->type() == QEvent::Paint) return paint(), true;
  const bool press = event->type() == QEvent::MouseButtonPress;
  if (!press && event->type() != QEvent::MouseMove && event->type() != QEvent::MouseButtonRelease) return false;
  const QPointF at = static_cast<QMouseEvent*>(event)->position();
  auto points = AnimationConfig::curve(now_).value_or(std::array{0.33, 0.33, 0.67, 0.67});
  if (now_ == "linear") points = {0.33, 0.33, 0.67, 0.67};  // 점이 끝에 겹쳐 있으면 잡을 수 없다
  if (press) {  // 가까운 쪽 점이 따라온다: 꼭 점을 맞춰 누르지 않아도 된다
    const auto far = [&](std::size_t i) { return QLineF(at, place(points[2 * i], points[2 * i + 1])).length(); };
    pulled_ = far(0) <= far(1) ? 0 : 1;
  }
  if (pulled_ && event->type() != QEvent::MouseButtonRelease) {
    const QPointF zero = place(0.0, 0.0), one = place(1.0, 1.0);
    const auto neat = [](double value) { return std::round(value * 100.0) / 100.0 + 0.0; };
    points[2 * *pulled_] = neat(std::clamp((at.x() - zero.x()) / (one.x() - zero.x()), 0.0, 1.0));
    points[2 * *pulled_ + 1] = neat(std::clamp((zero.y() - at.y()) / (zero.y() - one.y()), kLow, kHigh));
    QStringList text;
    for (const double value : points) text << QString::number(value, 'g', 4);
    choose("cubic-bezier(" + text.join(", ").toStdString() + ")", true);
  }
  if (event->type() == QEvent::MouseButtonRelease) pulled_.reset();
  return true;
}

void Curve::paint() {
  QPainter painter(canvas_);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.fillRect(canvas_->rect(), QColor(30, 31, 34));
  const QPointF zero = place(0.0, 0.0), one = place(1.0, 1.0);
  painter.fillRect(QRectF(QPointF(zero.x(), one.y()), QPointF(one.x(), zero.y())), QColor(40, 42, 47));
  painter.setPen(QPen(QColor(62, 65, 72), 1.0));
  for (int i = 0; i <= 4; ++i) painter.drawLine(place(i / 4.0, 0.0), place(i / 4.0, 1.0)), painter.drawLine(place(0.0, i / 4.0), place(1.0, i / 4.0));
  if (const auto points = AnimationConfig::curve(now_)) {
    const auto p = now_ == "linear" ? std::array{0.33, 0.33, 0.67, 0.67} : *points;
    painter.setPen(QPen(kArm, 1.6));
    painter.drawLine(zero, place(p[0], p[1])), painter.drawLine(one, place(p[2], p[3]));
    painter.setPen(QPen(kLine, 2.6));
    draw_curve(painter, QRectF(QPointF(zero.x(), one.y()), QPointF(one.x(), zero.y())), now_);
    painter.setPen(QPen(QColor(20, 22, 26), 1.5));
    for (const std::size_t i : {0U, 2U}) painter.setBrush(pulled_ && *pulled_ * 2 == i ? kLine : kArm), painter.drawEllipse(place(p[i], p[i + 1]), 7.0, 7.0);
  } else {
    painter.setPen(QPen(kLine, 2.6));
    draw_curve(painter, QRectF(QPointF(zero.x(), one.y()), QPointF(one.x(), zero.y())), now_);
  }
  const double x = std::min(1.0, clock_ / 0.75), y = AnimationConfig::eased(now_, x).value_or(x);  // 이 빠르기로 간다
  painter.setPen(Qt::NoPen), painter.setBrush(kLine);
  painter.drawEllipse(place(x, y), 4.0, 4.0);
  painter.setBrush(QColor(236, 110, 92));
  painter.drawEllipse(QPointF(canvas_->width() - 18.0, place(0.0, y).y()), 7.5, 7.5);
}

}  // namespace srf_simulator::editor
