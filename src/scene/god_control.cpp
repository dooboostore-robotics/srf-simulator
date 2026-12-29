#include "srf_simulator/scene/god_control.hpp"

#include <QButtonGroup>
#include <QComboBox>
#include <QCoreApplication>
#include <QFileDialog>
#include <QFrame>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QSignalBlocker>
#include <QSlider>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>

#include "srf_engine/util/i18n/error.hpp"

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

namespace {
struct ToolText {
  const char *icon, *name, *how;
};
constexpr std::array<ToolText, 7> kTools{{{"✋", "srf-simulator.god.hand", "srf-simulator.god.how_hand"},
                                          {"🔨", "srf-simulator.god.hammer", "srf-simulator.god.how_hammer"},
                                          {"💨", "srf-simulator.god.wind", "srf-simulator.god.how_wind"},
                                          {"📦", "srf-simulator.god.drop", "srf-simulator.god.how_drop"},
                                          {"🌋", "srf-simulator.god.quake", "srf-simulator.god.how_quake"},
                                          {"🚰", "srf-simulator.god.water", "srf-simulator.god.how_water"},
                                          {"🌧️", "srf-simulator.god.rain", "srf-simulator.god.how_rain"}}};
constexpr std::array<const char*, 11> kObjects{"slippery_plate", "rough_plate", "water_puddle", "cardboard_box", "coca_cola_can", "coca_cola_can_soft", "plain_bottle", "crate", "stool", "office_chair", "barrel"};
constexpr int kHoldMs = 150;  // 이보다 오래 누르면 치기가 아니라 누르기
QString say(const char* key) { return QString::fromUtf8(i18n::tr(key)); }
// 보통 화살표 옆에 도구의 그림
QCursor pointer(const char* icon, double ratio) {
  QPixmap picture(QSize(44, 44) * ratio);
  picture.setDevicePixelRatio(ratio), picture.fill(Qt::transparent);
  QPainter painter(&picture);
  painter.setRenderHint(QPainter::Antialiasing);
  QFont font;
  font.setPixelSize(24);
  painter.setFont(font);
  painter.drawText(QRectF(12, 12, 32, 32), Qt::AlignCenter, QString::fromUtf8(icon));
  painter.setPen(QPen(Qt::white, 1.4)), painter.setBrush(Qt::black);
  painter.drawPolygon(QPolygonF{{1, 1}, {1, 17}, {4.8, 13.5}, {7.4, 19.5}, {10, 18.4}, {7.5, 12.5}, {12.6, 12.3}});
  painter.end();
  return QCursor(picture, 1, 1);
}
// 빈 바닥에도 왼쪽 단추를 쓰는 도구: 화면은 오른쪽 끌기로 돌린다 (쓰는 동안에도)
bool aims(GodInput::Tool tool) {
  using Tool = GodInput::Tool;
  return tool != Tool::Hand && tool != Tool::Hammer && tool != Tool::Drop;
}
QString number(double value) { return QString::number(value, 'f', value < 9.95 ? 1 : 0); }
}  // namespace

GodControl::GodControl(QWidget& view, SharedScene& scene) : QObject(&view), view_(view), scene_(scene), action_("✋  " + say("srf-simulator.god.mode"), this) {
  action_.setCheckable(true), action_.setEnabled(false);
  action_.setShortcut(QKeySequence(Qt::Key_G));
  action_.setToolTip(say("srf-simulator.god.about") + "  (G)");
  connect(&action_, &QAction::toggled, this, &GodControl::turn);

  bar_ = new QFrame(&view);
  bar_->setObjectName("god");
  bar_->setCursor(Qt::ArrowCursor);
  bar_->setStyleSheet(R"(
    QFrame#god { background: rgba(18, 22, 30, 232); border: 1px solid #3a465c; border-radius: 14px; }
    QFrame#god QLabel { color: #c9d5e6; background: transparent; border: 0; }
    QFrame#god QLabel#how { color: #90a0b8; font-size: 11px; }
    QFrame#god QToolButton { color: #dfe8f5; background: transparent; border: 1px solid transparent; border-radius: 10px; padding: 5px 10px; font-size: 13px; }
    QFrame#god QToolButton:hover { background: #2a3447; }
    QFrame#god QToolButton:checked { background: #33507f; border-color: #6f9be0; }
    QFrame#god QComboBox { color: #dfe8f5; background: #242d3d; border: 1px solid #3a465c; border-radius: 8px; padding: 4px 8px; }
    QFrame#god QSlider::groove:horizontal { height: 4px; background: #3a465c; border-radius: 2px; }
    QFrame#god QSlider::sub-page:horizontal { background: #6f9be0; border-radius: 2px; }
    QFrame#god QSlider::handle:horizontal { width: 14px; height: 14px; margin: -5px 0; border-radius: 7px; background: #f0f5ff; })");
  auto* rows = new QVBoxLayout(bar_);
  rows->setContentsMargins(10, 8, 12, 8), rows->setSpacing(3);
  auto* row = new QHBoxLayout;
  row->setSpacing(4);
  tools_ = new QButtonGroup(bar_);
  for (std::size_t i = 0; i < kTools.size(); ++i) {
    auto* button = new QToolButton;
    button->setCheckable(true), button->setFocusPolicy(Qt::NoFocus);
    button->setToolTip(QString("%1  (%2)\n%3").arg(say(kTools[i].name)).arg(i + 1).arg(say(kTools[i].how)));
    tools_->addButton(button, static_cast<int>(i));
    row->addWidget(button);
  }
  connect(tools_, &QButtonGroup::idClicked, this, [this](int id) { choose(id); });
  objects_ = new QComboBox;
  objects_->setFocusPolicy(Qt::NoFocus);
  for (const char* name : kObjects) objects_->addItem(QString(name).replace('_', ' '), QString("package://srf_simulator/objects/%1.yaml").arg(name));
  objects_->addItem(say("srf-simulator.god.from_a_file"));
  connect(objects_, &QComboBox::activated, this, [this] { choose_object(); });
  row->addWidget(objects_);
  row->addSpacing(10);
  strength_ = new QLabel(say("srf-simulator.god.strength"));
  row->addWidget(strength_);
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setRange(0, 300), slider_->setFixedWidth(110), slider_->setFocusPolicy(Qt::NoFocus);  // 1 N … 1000 N, 자릿수로
  connect(slider_, &QSlider::valueChanged, this, [this](int value) { set_strength(std::pow(10.0, value / 100.0)); });
  row->addWidget(slider_);
  newtons_ = new QLabel;
  newtons_->setFixedWidth(52);
  row->addWidget(newtons_);
  rows->addLayout(row);
  how_ = new QLabel;
  how_->setObjectName("how"), how_->setAlignment(Qt::AlignCenter), how_->setWordWrap(true);
  rows->addWidget(how_, 0, Qt::AlignHCenter);
  bar_->hide();

  note_ = new QLabel(&view);
  note_->setAttribute(Qt::WA_TransparentForMouseEvents);
  note_->setStyleSheet("color: #ffe08a; background: rgba(18, 22, 30, 210); border-radius: 8px; padding: 3px 8px; font-weight: 600;");
  note_->hide();

  set_strength(input_.strength);
  timer_.setInterval(16);
  connect(&timer_, &QTimer::timeout, this, &GodControl::follow);
  view.installEventFilter(this);
}

void GodControl::run(SimulationRunner* runner) {
  if (runner == nullptr) runner_ = nullptr;  // 끄되, 사라질 월드는 건드리지 않는다
  action_.setChecked(false);
  runner_ = runner;
  action_.setEnabled(runner != nullptr);
}

void GodControl::turn(bool on) {
  if (runner_ != nullptr && on) {
    link_ = std::make_shared<GodLink>();
    god_ = std::make_shared<WorldObject*>(nullptr);
    runner_->post([god = god_, link = link_](World& world) { *god = world.add(std::make_unique<God>(link)); });
  } else if (runner_ != nullptr) {
    runner_->post([god = god_](World& world) { world.remove(*god); });
  }
  left_ = looking_ = turning_ = false, input_.push = input_.grab = false, input_.strikes = 0, input_.lift = 0.0, ticks_ = 0, movable_ = false;
  bar_->setVisible(on), note_->hide();
  if (on) {
    cursor_ = view_.mapFromGlobal(QCursor::pos());
    input_.present = view_.rect().contains(cursor_.toPoint());
    view_.setMouseTracking(true);
    choose(static_cast<int>(input_.tool));
    view_.setFocus();
    timer_.start();
  } else {
    timer_.stop();
    view_.unsetCursor();
  }
}

void GodControl::choose(int tool) {
  input_.tool = static_cast<GodInput::Tool>(tool), input_.push = left_ = false;
  tools_->button(tool)->setChecked(true);
  for (std::size_t i = 0; i < kTools.size(); ++i)  // 이름은 고른 것만: 좁은 화면에도 들어가게
    tools_->button(static_cast<int>(i))->setText(static_cast<int>(i) == tool ? QString(kTools[i].icon) + "  " + say(kTools[i].name) : QString(kTools[i].icon));
  view_.setCursor(pointer(kTools[static_cast<std::size_t>(tool)].icon, view_.devicePixelRatioF()));
  how_->setText(say(kTools[static_cast<std::size_t>(tool)].how) + "\n" + say(aims(input_.tool) ? "srf-simulator.god.how_all_aiming" : "srf-simulator.god.how_all"));
  const bool drop = input_.tool == GodInput::Tool::Drop;
  objects_->setVisible(drop);
  for (QWidget* one : {static_cast<QWidget*>(strength_), static_cast<QWidget*>(slider_), static_cast<QWidget*>(newtons_)}) one->setVisible(!drop && input_.tool != GodInput::Tool::Water && input_.tool != GodInput::Tool::Rain);
  if (input_.tool == GodInput::Tool::Drop && !input_.object) choose_object();
  place();
}

void GodControl::choose_object() {
  QString path = objects_->currentData().toString();
  if (path.isEmpty()) path = QFileDialog::getOpenFileName(&view_, say("srf-simulator.god.from_a_file"), {}, "*.yaml");
  if (path.isEmpty()) return;
  try {  // 따로 만든 세상에 놓아 본다: 못 만드는 물건이면 도는 세상에 넣기 전에 안다. 그 모습을 커서로 쓴다
    ObjectConfig config = ObjectConfig::load(path.toStdString(), with_simulator_package({}));
    config.name = std::filesystem::path(path.toStdString()).stem().string();
    config.pose = {};
    World alone;
    alone.enable_physics();
    alone.add(config);
    alone.step(0.002);
    auto looks = std::make_shared<std::vector<RobotVisual>>();
    for (const auto& object : alone.objects()) object->visuals(*looks);
    std::erase_if(*looks, [](const RobotVisual& one) { return one.decal; });
    input_.object = std::make_shared<const ObjectConfig>(std::move(config)), input_.preview = std::move(looks);
  } catch (const std::exception& error) {
    input_.object.reset(), input_.preview.reset();
    how_->setText(QString::fromStdString(i18n::local_message(error)));
    place();
  }
}

void GodControl::set_strength(double newton) {
  input_.strength = std::clamp(newton, 1.0, 1000.0);
  newtons_->setText(number(input_.strength) + " N");
  const QSignalBlocker quiet(slider_);
  slider_->setValue(static_cast<int>(std::lround(100.0 * std::log10(input_.strength))));
}

void GodControl::press(Qt::MouseButton button) {
  using Tool = GodInput::Tool;
  if (button == Qt::RightButton) {
    input_.grab = true, input_.lift = 0.0;
    return;
  }
  left_ = true;
  pressed_.start();
  if (input_.tool != Tool::Hand && input_.tool != Tool::Hammer) input_.push = true;
}

void GodControl::release(Qt::MouseButton button) {
  using Tool = GodInput::Tool;
  if (button == Qt::RightButton) {
    input_.grab = false;
    return;
  }
  if (left_ && !input_.push && (input_.tool == Tool::Hand || input_.tool == Tool::Hammer)) ++input_.strikes;
  left_ = input_.push = false;
}

void GodControl::turn_view(QEvent::Type type) {
  QMouseEvent event(type, cursor_, view_.mapToGlobal(cursor_), type == QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton, type == QEvent::MouseButtonRelease ? Qt::NoButton : Qt::LeftButton, Qt::NoModifier);
  passing_ = true;
  QCoreApplication::sendEvent(&view_, &event);
  passing_ = false;
}

void GodControl::follow() {
  using Tool = GodInput::Tool;
  if (left_ && (input_.tool == Tool::Hand || input_.tool == Tool::Hammer) && (pressed_.elapsed() > kHoldMs || (cursor_ - pressed_at_).manhattanLength() > 6.0)) input_.push = true;
  if (scene_.camera) {
    const render::Camera camera = scene_.camera();
    const render::Vec3 way = camera.world_from_optical.rotate({(cursor_.x() - camera.cx) / camera.fx, (cursor_.y() - camera.cy) / camera.fy, 1.0});
    const double length = std::sqrt(way.x * way.x + way.y * way.y + way.z * way.z);
    input_.eye = {camera.world_from_optical.t.x, camera.world_from_optical.t.y, camera.world_from_optical.t.z};
    input_.look = {way.x / length, way.y / length, way.z / length};
  }
  GodState state;
  {
    std::lock_guard<std::mutex> lock(link_->mutex);
    link_->input = input_;
    state = link_->state;
  }
  if (state.ticks != ticks_) ticks_ = state.ticks, moved_.start();
  movable_ = state.movable && moved_.elapsed() < 250;  // 멈춰 있으면 손도 멈춰 있다
  QString note;
  if (state.held > 0.0) note = number(state.held) + " kg" + (state.too_heavy ? "  ·  " + say("srf-simulator.god.too_heavy") : QString());
  else if (input_.push && (input_.tool == Tool::Hand || input_.tool == Tool::Hammer)) note = number(state.force) + " N";
  else if (input_.push && (input_.tool == Tool::Wind || input_.tool == Tool::Quake)) note = number(input_.strength) + " N";
  note_->setVisible(!note.isEmpty());
  if (note.isEmpty()) return;
  note_->setText(note), note_->adjustSize();
  note_->move(std::min(static_cast<int>(cursor_.x()) + 26, view_.width() - note_->width()), std::max(static_cast<int>(cursor_.y()) - 40, 0));
}

void GodControl::place() {
  how_->setFixedWidth(std::clamp(view_.width() - 60, 200, 600));
  how_->setFixedHeight(how_->heightForWidth(how_->width()));  // 줄이 바뀌는 글의 높이는 Qt 가 틀리게 어림한다
  bar_->layout()->activate();
  bar_->resize(bar_->sizeHint());
  bar_->move(std::max(0, (view_.width() - bar_->width()) / 2), view_.height() - bar_->height() - 14);
  bar_->raise();
}

bool GodControl::eventFilter(QObject* watched, QEvent* event) {
  if (watched != &view_ || !action_.isChecked() || passing_) return false;
  switch (event->type()) {
    case QEvent::Resize: place(); return false;
    case QEvent::Enter: input_.present = true; return false;
    case QEvent::Leave: input_.present = left_ || input_.grab; return false;
    case QEvent::FocusOut:
      left_ = input_.push = input_.grab = false;
      return false;
    case QEvent::ShortcutOverride: {  // 창의 단축키 (편집기의 1 · 3 = 보는 쪽) 보다 먼저
      const int key = static_cast<QKeyEvent*>(event)->key();
      if (key == Qt::Key_Escape || (key >= Qt::Key_1 && key <= Qt::Key_7)) return event->accept(), true;
      return false;
    }
    case QEvent::KeyPress: {
      const int key = static_cast<QKeyEvent*>(event)->key();
      if (key == Qt::Key_Escape) return action_.setChecked(false), true;
      if (key < Qt::Key_1 || key > Qt::Key_7) return false;
      choose(key - Qt::Key_1);
      return true;
    }
    case QEvent::Wheel: {
      const double notches = static_cast<QWheelEvent*>(event)->angleDelta().y() / 120.0;
      if (input_.grab) input_.lift += 0.05 * notches;
      else if (left_) set_strength(input_.strength * std::pow(1.15, notches));
      else return false;
      return true;
    }
    case QEvent::MouseButtonPress:
    case QEvent::MouseButtonDblClick: {
      const auto* mouse = static_cast<QMouseEvent*>(event);
      cursor_ = mouse->position(), input_.present = true;
      if (mouse->button() == Qt::RightButton && aims(input_.tool) && !input_.grab && !looking_ && (left_ || !movable_)) {
        turning_ = true;
        turn_view(QEvent::MouseButtonPress);
        return true;
      }
      if (left_ || input_.grab || turning_) {
        if (turning_ && !left_ && mouse->button() == Qt::LeftButton) press(Qt::LeftButton);  // 돌리다가 불기
        return true;
      }
      const bool empty = mouse->button() == Qt::LeftButton ? (input_.tool == GodInput::Tool::Drop || (!movable_ && !aims(input_.tool))) : !movable_;
      pressed_at_ = cursor_;
      if (empty || mouse->button() == Qt::MiddleButton || (mouse->modifiers() & (Qt::AltModifier | Qt::ControlModifier | Qt::MetaModifier))) return looking_ = true, false;  // 평소처럼 화면이 돈다
      view_.setFocus();
      press(mouse->button());
      return true;
    }
    case QEvent::MouseMove: {
      cursor_ = static_cast<QMouseEvent*>(event)->position();
      input_.present = left_ || input_.grab || view_.rect().contains(cursor_.toPoint());
      if (turning_) turn_view(QEvent::MouseMove);
      return !looking_;
    }
    case QEvent::MouseButtonRelease:
      cursor_ = static_cast<QMouseEvent*>(event)->position();
      if (looking_) {  // 떨어뜨리기는 끌지 않은 클릭
        const auto* mouse = static_cast<QMouseEvent*>(event);
        if (input_.tool == GodInput::Tool::Drop && mouse->button() == Qt::LeftButton && mouse->modifiers() == Qt::NoModifier && (cursor_ - pressed_at_).manhattanLength() < 5.0) ++input_.strikes;
        return looking_ = false;
      }
      if (turning_ && static_cast<QMouseEvent*>(event)->button() == Qt::RightButton) {
        turning_ = false;
        turn_view(QEvent::MouseButtonRelease);
        return true;
      }
      release(static_cast<QMouseEvent*>(event)->button());
      return true;
    default: return false;
  }
}

}  // namespace srf_simulator
