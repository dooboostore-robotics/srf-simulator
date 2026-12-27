#include "timeline.hpp"

#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>

#include "srf_engine/util/i18n.hpp"
#include "srf_simulator/config/object_config.hpp"

namespace srf_simulator::editor {

namespace i18n = srf_engine::i18n;
using srf_engine::Json;

namespace {
constexpr double kSide = 16.0;  // 눈금의 양옆
constexpr const char* kTracks[] = {"x", "y", "z", "roll", "pitch", "yaw"};
double at_of(const std::string& name) { return name == "from" ? 0.0 : name == "to" ? 1.0 : std::atof(name.c_str()) / 100.0; }
std::string name_of(double at) { return at <= 0.0 ? "from" : at >= 1.0 ? "to" : QString::number(at * 100.0, 'g', 4).toStdString() + "%"; }
}  // namespace

Timeline::Timeline(Documents& documents, QWidget* parent) : QWidget(parent), documents_(documents) {
  setAttribute(Qt::WA_StyledBackground);
  setStyleSheet("Timeline { background: #2b2d31; }");
  play_ = new QToolButton;
  play_->setText("▶"), play_->setCheckable(true), play_->setFixedSize(34, 30);
  play_->setToolTip(i18n::tr("srf-simulator.editor.preview"));
  auto* add = new QToolButton;
  add->setText("+ ◆"), add->setFixedHeight(30);
  add->setToolTip(i18n::tr("srf-simulator.editor.add_key"));
  ruler_ = new QWidget;
  ruler_->setMouseTracking(true);
  ruler_->installEventFilter(this);
  ruler_->setToolTip(i18n::tr("srf-simulator.editor.about_timeline"));
  values_ = new QWidget;
  value_line_ = new QHBoxLayout(values_);
  value_line_->setContentsMargins(0, 0, 0, 0), value_line_->setSpacing(4);
  ruler_->setFixedHeight(50);
  auto* line = new QHBoxLayout;
  line->addWidget(play_), line->addWidget(add), line->addWidget(ruler_, 1);
  auto* rows = new QVBoxLayout(this);  // 고른 키의 값은 아래 줄에: 여섯 칸이 눈금을 밀지 않게
  rows->setContentsMargins(8, 4, 8, 4), rows->setSpacing(2);
  rows->addLayout(line), rows->addWidget(values_, 0, Qt::AlignHCenter);
  connect(play_, &QToolButton::toggled, this, [this](bool on) {
    play_->setText(on ? "■" : "▶");
    now_.reset();
    ruler_->update();
    emit held(std::nullopt);
    emit played(on);
  });
  connect(add, &QToolButton::clicked, this, [this] { add_key(now_.value_or(0.5)); });
  connect(&documents_, &Documents::changed, this, &Timeline::refresh);
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });
  hide();
}

void Timeline::show_node(const std::string& path, const Keys& at) {
  if (path == path_ && at == at_) return;
  stop();
  path_ = path, at_ = at, chosen_.clear();
  refresh();
}

void Timeline::stop() {
  play_->setChecked(false);
  if (!now_) return;
  now_.reset();
  ruler_->update();
  emit held(std::nullopt);
}

Keys Timeline::in(const std::string& key) const {
  Keys out = at_;
  out.insert(out.end(), {"animation", "keyframes", key});
  return out;
}

void Timeline::refresh() {
  Json object;
  try {
    if (!path_.empty()) object = Documents::at(documents_.effective(path_), at_);
  } catch (const std::exception&) {
    return;  // 읽히지 않는 글: 화면이 까닭을 말한다
  }
  keys_.clear();
  for (const auto& [name, value] : object["animation"]["keyframes"].as_object()) if (!value.is_null()) keys_.push_back({name, at_of(name)});
  std::sort(keys_.begin(), keys_.end(), [](const Key& a, const Key& b) { return a.at < b.at; });
  if (keys_.empty()) stop();
  setVisible(!keys_.empty());
  const std::string joint = object["joint"]["type"].as_string();
  jointed_ = !joint.empty() && joint != "fixed" && joint != "floating", slides_ = joint == "prismatic";
  duration_ = object["animation"]["duration"].as_double(1.0);
  if (std::none_of(keys_.begin(), keys_.end(), [&](const Key& key) { return key.name == chosen_; })) chosen_.clear();
  show_values();
  ruler_->update();
}

// 고른 키의 값. 각은 도로 보인다
void Timeline::show_values() {
  struct Track {
    QString label;
    Keys at;
    double unit;
  };
  std::vector<Track> tracks;
  if (!chosen_.empty()) {
    if (jointed_) tracks.push_back({slides_ ? "m" : "°", in(chosen_), slides_ ? 1.0 : M_PI / 180.0});
    else
      for (std::size_t i = 0; i < 6; ++i) {
        Keys at = in(chosen_);
        at.push_back(kTracks[i]);
        tracks.push_back({QString(kTracks[i]).left(5) + (i < 3 ? " m" : " °"), at, i < 3 ? 1.0 : M_PI / 180.0});
      }
  }
  values_->setVisible(!tracks.empty());
  // 같은 칸들이면 값만 바꾼다 (치던 자리가 남는다)
  const auto boxes = values_->findChildren<QDoubleSpinBox*>();
  if (values_->property("key").toString() != QString::fromStdString(chosen_) || boxes.size() != static_cast<qsizetype>(tracks.size())) {
    while (auto* item = value_line_->takeAt(0)) {
      if (item->widget() != nullptr) item->widget()->hide(), item->widget()->setParent(nullptr), item->widget()->deleteLater();
      delete item;
    }
    values_->setProperty("key", QString::fromStdString(chosen_));
    for (const auto& track : tracks) {
      auto* box = new QDoubleSpinBox;
      box->setRange(-1e5, 1e5), box->setDecimals(track.unit == 1.0 ? 3 : 1), box->setSingleStep(track.unit == 1.0 ? 0.05 : 5.0);
      box->setKeyboardTracking(false), box->setButtonSymbols(QAbstractSpinBox::NoButtons), box->setFixedWidth(62);
      connect(box, &QDoubleSpinBox::valueChanged, this, [this, track](double value) {
        std::string tag = "key";
        for (const auto& one : track.at) tag += "/" + one;
        change([&] { documents_.set(path_, track.at, Json(std::round(value * track.unit * 1e4) / 1e4), tag); });
      });
      value_line_->addWidget(new QLabel(track.label)), value_line_->addWidget(box);
    }
  }
  const auto now = values_->findChildren<QDoubleSpinBox*>();
  for (std::size_t i = 0; i < tracks.size() && i < static_cast<std::size_t>(now.size()); ++i) {
    const QSignalBlocker quiet(now[static_cast<qsizetype>(i)]);
    now[static_cast<qsizetype>(i)]->setValue(Documents::at(documents_.effective(path_), tracks[i].at).as_double() / tracks[i].unit);
  }
}

void Timeline::change(const std::function<void()>& what) {
  try {
    what();
  } catch (const std::exception& error) {
    emit failed(QString::fromStdString(i18n::local_message(error)));
  }
}

// 새 키: 지금 그 순간의 값 그대로
void Timeline::add_key(double at) {
  const std::string name = name_of(std::round(at * 100.0) / 100.0);
  const Json object = Documents::at(documents_.effective(path_), at_);
  AnimationConfig animation;
  if (const auto text = object["animation"]["timing_function"]; text.is_string() && AnimationConfig::curve(text.as_string())) animation.timing_function = text.as_string();
  for (const auto& key : keys_) {
    if (key.name == name) return;
    AnimationConfig::Keyframe one{key.at, {}};
    const Json value = object["animation"]["keyframes"][key.name];
    if (jointed_) one.values[""] = value.as_double();
    for (const auto& [track, number] : value.as_object()) if (number.is_number()) one.values[track] = number.as_double();
    animation.keyframes.push_back(one);
  }
  const auto value = [&](const char* track, double base) { return Json(std::round(animation.value(track, base, at_of(name)) * 1e4) / 1e4 + 0.0); };
  Json made;
  if (jointed_) {
    made = value("", object["joint"]["position"].as_double());
  } else {
    made = Json::object();
    for (const char* track : kTracks) if (std::any_of(animation.keyframes.begin(), animation.keyframes.end(), [&](const auto& key) { return key.values.count(track) > 0; })) made[track] = value(track, 0.0);
  }
  chosen_ = name;
  change([&] { documents_.set(path_, in(name), made); });
  now_ = at_of(name);
  emit held(now_);
}

double Timeline::x_of(double progress) const { return kSide + progress * (ruler_->width() - 2.0 * kSide); }
double Timeline::progress_at(double x) const { return std::clamp((x - kSide) / std::max(1.0, ruler_->width() - 2.0 * kSide), 0.0, 1.0); }

bool Timeline::eventFilter(QObject* watched, QEvent* event) {
  if (watched != ruler_) return QWidget::eventFilter(watched, event);
  if (event->type() == QEvent::Paint) {
    paint_ruler();
    return true;
  }
  const auto* mouse = event->type() == QEvent::MouseButtonPress || event->type() == QEvent::MouseMove || event->type() == QEvent::MouseButtonRelease || event->type() == QEvent::MouseButtonDblClick ? static_cast<QMouseEvent*>(event) : nullptr;
  if (mouse == nullptr) return false;
  const double x = mouse->position().x();
  const auto hold = [&](double at) {
    if (play_->isChecked()) play_->setChecked(false);
    now_ = at;
    ruler_->update();
    emit held(now_);
  };
  if (event->type() == QEvent::MouseButtonPress) {
    const auto hit = std::find_if(keys_.begin(), keys_.end(), [&](const Key& key) { return std::fabs(x_of(key.at) - x) < 9.0; });
    if (mouse->button() == Qt::RightButton) {
      if (hit == keys_.end() || keys_.size() < 2) return true;  // 키가 하나는 있어야 한다
      const std::string name = hit->name;
      change([&] { documents_.remove(path_, in(name)); });
      return true;
    }
    chosen_ = hit != keys_.end() ? hit->name : std::string();
    dragging_ = hit != keys_.end(), ++drags_;
    show_values();
    hold(hit != keys_.end() ? hit->at : progress_at(x));
  } else if (event->type() == QEvent::MouseMove && (mouse->buttons() & Qt::LeftButton)) {
    const double at = std::round(progress_at(x) * 100.0) / 100.0;
    if (dragging_ && name_of(at) != chosen_ && std::none_of(keys_.begin(), keys_.end(), [&](const Key& key) { return key.name == name_of(at); })) {
      const std::string from = std::exchange(chosen_, name_of(at));
      change([&] { documents_.rename(path_, in(from), chosen_, "key " + std::to_string(drags_)); });
    }
    if (!dragging_ || name_of(at) == chosen_) hold(at);
  } else if (event->type() == QEvent::MouseButtonRelease) {
    dragging_ = false;
  } else if (event->type() == QEvent::MouseButtonDblClick && chosen_.empty()) {
    add_key(progress_at(x));
  }
  return true;
}

void Timeline::paint_ruler() {
  QPainter painter(ruler_);
  painter.setRenderHint(QPainter::Antialiasing);
  const double middle = ruler_->height() * 0.4;
  painter.setPen(QPen(QColor(78, 81, 87), 4.0, Qt::SolidLine, Qt::RoundCap));
  painter.drawLine(QPointF(x_of(0.0), middle), QPointF(x_of(1.0), middle));
  QFont small = font();
  small.setPointSizeF(9.0);
  painter.setFont(small);
  for (int i = 0; i <= 10; ++i) {
    const double x = x_of(i / 10.0);
    painter.setPen(QPen(QColor(110, 114, 122), 1.0));
    painter.drawLine(QPointF(x, middle + 8.0), QPointF(x, middle + 13.0));
    if (i % 5 == 0) painter.drawText(QRectF(x - 30.0, middle + 12.0, 60.0, 16.0), Qt::AlignCenter, QString("%1 s").arg(duration_ * i / 10.0, 0, 'g', 3));
  }
  if (now_) {
    painter.setPen(QPen(QColor(255, 214, 60), 2.0));
    painter.drawLine(QPointF(x_of(*now_), 1.0), QPointF(x_of(*now_), middle + 12.0));
  }
  for (const auto& key : keys_) {
    const double x = x_of(key.at), r = key.name == chosen_ ? 8.0 : 6.5;
    painter.setPen(QPen(QColor(20, 22, 26), 1.4));
    painter.setBrush(key.name == chosen_ ? QColor(255, 214, 60) : QColor(90, 210, 255));
    painter.drawPolygon(QPolygonF{QPointF(x, middle - r), QPointF(x + r, middle), QPointF(x, middle + r), QPointF(x - r, middle)});
  }
}

}  // namespace srf_simulator::editor
