#include "srf_engine/util/i18n.hpp"
#include "srf_simulator/view/simulator_view.hpp"

#include <QFocusEvent>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QResizeEvent>
#include <QTimer>
#include <QWheelEvent>

#include "srf_simulator/view/render/gpu_renderer.hpp"

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

SimulatorView::SimulatorView(std::vector<Wall> walls, SnapshotStore& store, srf_engine::Node& node, std::string teleop_topic, QWidget* parent)
    : QWidget(parent), store_(store), scene_(std::move(walls)), teleop_(node, std::move(teleop_topic)) {
  setFocusPolicy(Qt::StrongFocus);
  setMouseTracking(true);
  setMinimumSize(520, 420);
  teleop_timer_ = new QTimer(this);
  connect(teleop_timer_, &QTimer::timeout, this, [this] { teleop_.publish(); });
  teleop_timer_->start(50);

  // 렌더러 고르기: 기본은 GPU (Qt RHI), 안 되면 CPU. SRF_SIM_RENDER=cpu 로 CPU 강제
  gpu_ = GpuRenderer::create(this);
  if (gpu_) {
    // 그리는 도중에 실패 신호가 올 수 있어, 객체를 버리는 일은 이벤트 루프로 미룬다
    connect(gpu_.get(), &GpuRenderer::failed, this, &SimulatorView::use_cpu_renderer, Qt::QueuedConnection);
    connect(gpu_.get(), &GpuRenderer::frame_submitted, this, [this] { fps_.tick(); });  // fps = 실제로 그려 낸 프레임
    overlay_ = new HudOverlay([this](QPainter& painter) { paint_hud(painter); }, this);
    gpu_->set_geometry(rect());
    overlay_->setGeometry(rect());
    overlay_->show();
    overlay_->raise();
  }
}

SimulatorView::~SimulatorView() = default;

void SimulatorView::use_cpu_renderer() {
  qWarning("%s", i18n::tr("[srf_simulator] rendering on the GPU failed, using the CPU (QPainter)"));
  gpu_.reset();
  if (overlay_ != nullptr) {
    overlay_->hide();
    overlay_->deleteLater();
    overlay_ = nullptr;
  }
  update();
}

void SimulatorView::reset_camera() {
  camera_.reset();
  update();
}

void SimulatorView::set_camera_distance(double distance) {
  camera_.set_distance(distance);
  update();
}

void SimulatorView::set_camera_view(double yaw, double pitch, double distance) {
  camera_.set_view(yaw, pitch, distance);
  update();
}

void SimulatorView::set_follow(bool follow) {
  camera_.set_follow(follow);
  update();
}

void SimulatorView::set_move_object_handler(std::function<void(int, double, double, double, double)> handler) { drag_.set_handler(std::move(handler)); }

QString SimulatorView::help_text() const {
  return QStringLiteral(
      "truth view · W/A/S/D drive · Q/Z speed · F follow · L lidar · T ceiling · C overview · Alt+drag move · Alt+Shift height · Alt+wheel rotate · drag orbit · wheel zoom");
}

HudState SimulatorView::hud_state() const {
  const char* ceiling = ceiling_mode_ == CeilingMode::Auto ? "auto" : ceiling_mode_ == CeilingMode::Show ? "show" : "hide";
  return {fps_.fps(), camera_.following(), show_scan_, teleop_.scale(), ceiling};
}

void SimulatorView::paint_hud(QPainter& painter) {
  if (const auto snapshot = store_.latest()) draw_hud(painter, *snapshot, hud_state());
  else draw_waiting(painter);
}

QImage SimulatorView::grab_frame() {
  if (gpu_ == nullptr) return grab().toImage();
  QImage image = gpu_->grab();
  QPainter painter(&image);
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.scale(static_cast<double>(image.width()) / std::max(1, width()), static_cast<double>(image.height()) / std::max(1, height()));
  paint_hud(painter);
  return image;
}

void SimulatorView::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  if (gpu_) gpu_->set_geometry(rect());
  if (overlay_ != nullptr) overlay_->setGeometry(rect());
}

void SimulatorView::paintEvent(QPaintEvent*) {
  const auto snapshot = store_.latest();
  if (snapshot) camera_.track({static_cast<float>(snapshot->robot_pose.x), static_cast<float>(snapshot->robot_pose.y), 0.1F});
  camera_.update(width(), height());
  scene_.assemble(snapshot.get(), camera_.eye(), ceiling_mode_);
  if (gpu_) {
    gpu_->build(camera_, scene_, snapshot.get(), show_scan_);
    gpu_->update();
    overlay_->update();
    return;
  }
  QPainter painter(this);
  cpu_renderer_.paint(painter, camera_, scene_, snapshot.get(), show_scan_);
  paint_hud(painter);
  fps_.tick();
}

void SimulatorView::mousePressEvent(QMouseEvent* event) {
  setFocus(Qt::MouseFocusReason);
  last_mouse_ = event->position().toPoint();
  if (event->button() == Qt::LeftButton && event->modifiers().testFlag(Qt::AltModifier)) {
    if (drag_.begin(camera_, store_.latest().get(), event->position(), event->modifiers().testFlag(Qt::ShiftModifier))) {
      setCursor(Qt::ClosedHandCursor);
      update();
    }
    return;
  }
  if (event->button() == Qt::LeftButton) orbiting_ = true;
  else if (event->button() == Qt::RightButton || event->button() == Qt::MiddleButton) panning_ = true;
}

void SimulatorView::mouseMoveEvent(QMouseEvent* event) {
  const QPoint current = event->position().toPoint();
  const QPoint delta = current - last_mouse_;
  last_mouse_ = current;
  if (drag_.active()) {
    drag_.drag(camera_, event->position(), delta.y());
  } else if (orbiting_) {
    camera_.orbit(delta.x(), delta.y());
  } else if (panning_) {
    camera_.pan(delta.x(), delta.y());
  } else {
    return;
  }
  update();
}

void SimulatorView::mouseReleaseEvent(QMouseEvent*) {
  if (drag_.active()) {
    drag_.end();
    unsetCursor();
    update();
    return;
  }
  orbiting_ = false;
  panning_ = false;
}

void SimulatorView::wheelEvent(QWheelEvent* event) {
  // Alt+휠: 커서 아래 물체를 돌린다 (한 칸 15°)
  if (event->modifiers().testFlag(Qt::AltModifier)) {
    const double steps = (event->angleDelta().y() != 0 ? event->angleDelta().y() : event->angleDelta().x()) / 120.0;
    if (drag_.rotate_at(camera_, store_.latest().get(), event->position(), steps * 15.0 * 3.14159265358979 / 180.0)) {
      event->accept();
      return;
    }
  }
  camera_.zoom(event->angleDelta().y());
  update();
}

void SimulatorView::keyPressEvent(QKeyEvent* event) {
  if (event->isAutoRepeat()) return;
  if (teleop_.press(event->key())) {
    event->accept();
    return;
  }
  switch (event->key()) {
    case Qt::Key_Q: teleop_.faster(); return;
    case Qt::Key_Z: teleop_.slower(); return;
    case Qt::Key_F: set_follow(!camera_.following()); return;
    case Qt::Key_L:
      show_scan_ = !show_scan_;
      update();
      return;
    case Qt::Key_T:  // 천장: 자동 → 항상 보임 → 항상 숨김
      ceiling_mode_ = ceiling_mode_ == CeilingMode::Auto ? CeilingMode::Show : ceiling_mode_ == CeilingMode::Show ? CeilingMode::Hide : CeilingMode::Auto;
      update();
      return;
    case Qt::Key_C:
    case Qt::Key_R: reset_camera(); return;
    case Qt::Key_Escape: window()->close(); return;
    default: QWidget::keyPressEvent(event); return;
  }
}

void SimulatorView::keyReleaseEvent(QKeyEvent* event) {
  if (!event->isAutoRepeat()) teleop_.release(event->key());
}

void SimulatorView::focusOutEvent(QFocusEvent*) {
  teleop_.clear();
  orbiting_ = false;
  panning_ = false;
}

}  // namespace srf_simulator
