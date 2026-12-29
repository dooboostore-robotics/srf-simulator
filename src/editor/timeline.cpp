#include "timeline.hpp"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "connect.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_simulator::editor {

namespace i18n = srf_engine::i18n;
using srf_engine::Json;

namespace {
constexpr double kSide = 14.0, kRuler = 24.0, kRow = 22.0;
const QColor kHead(255, 92, 92), kChosen(255, 214, 60);
const std::vector<std::string> kPose{"x", "y", "z", "roll", "pitch", "yaw"};
double at_of(const std::string& name) { return name == "from" ? 0.0 : name == "to" ? 1.0 : std::atof(name.c_str()) / 100.0; }
std::string name_of(double at) { return at <= 1e-6 ? "from" : at >= 1.0 - 1e-6 ? "to" : QString::number(at * 100.0, 'g', 6).toStdString() + "%"; }
long ms(double time) { return std::lround(time * 1000.0); }
double rounded(double value) { return std::round(value * 1e4) / 1e4 + 0.0; }
QColor color_of(const std::string& track) {
  if (track == "x" || track == "roll") return {236, 92, 92};
  if (track == "y" || track == "pitch") return {92, 200, 110};
  if (track == "z" || track == "yaw") return {104, 150, 255};
  return {255, 165, 70};
}
bool turns(const std::string& track, bool slides) { return track.empty() ? !slides : track == "roll" || track == "pitch" || track == "yaw"; }
QToolButton* button(const QString& text, const char* about) {
  auto* out = new QToolButton;
  out->setText(text), out->setToolTip(i18n::tr(about)), out->setFixedSize(std::max(30, out->sizeHint().width()), 26), out->setFocusPolicy(Qt::NoFocus);
  return out;
}
}  // namespace

Timeline::Timeline(Documents& documents, QWidget* parent) : QWidget(parent), documents_(documents) {
  setAttribute(Qt::WA_StyledBackground);
  setStyleSheet("Timeline { background: #2b2d31; } QToolButton { padding: 2px 4px; } QToolButton#record:checked { background: #b3373b; color: white; }");

  start_ = new QWidget;  // 아직 움직임이 없다
  auto* first = new QHBoxLayout(start_);
  first->setContentsMargins(0, 0, 0, 0);
  auto* make = new QPushButton(i18n::tr("srf-simulator.editor.make_motion"));
  make->setObjectName("make_motion"), make->setFocusPolicy(Qt::NoFocus);
  first->addWidget(make), first->addWidget(new QLabel(i18n::tr("srf-simulator.editor.about_make_motion")), 1);
  connect(make, &QPushButton::clicked, this, [this] {
    starting_ = true;  // 만들어지면 바로 첫 순간에 선다
    emit wanted();
    starting_ = false;
  });

  record_ = button("●  " + QString(i18n::tr("srf-simulator.editor.record")), "srf-simulator.editor.about_record");
  record_->setObjectName("record"), record_->setCheckable(true);
  auto* back = button("⏮", "srf-simulator.editor.to_start");
  auto* before = button("◀◆", "srf-simulator.editor.key_before");
  play_ = button("▶", "srf-simulator.editor.preview");
  play_->setObjectName("preview"), play_->setCheckable(true);
  auto* after = button("◆▶", "srf-simulator.editor.key_after");
  auto* add = button("+ ◆", "srf-simulator.editor.add_key");
  auto* curve = button("", "srf-simulator.editor.about_curve");  // 그림은 곡선 하나
  QPixmap picture(44, 32);
  picture.setDevicePixelRatio(2.0), picture.fill(Qt::transparent);
  QPainter painter(&picture);
  painter.setRenderHint(QPainter::Antialiasing), painter.setPen(QPen(kChosen, 2.0));
  draw_curve(painter, QRectF(3.0, 3.0, 16.0, 10.0), "ease-in-out");
  painter.end();
  curve->setObjectName("curve_button"), curve->setIcon(QIcon(picture)), curve->setIconSize({22, 16});
  curve_ = new Curve(this);
  clock_ = new QLabel;
  length_ = new QDoubleSpinBox;
  length_->setObjectName("length"), length_->setRange(0.05, 3600.0), length_->setDecimals(2), length_->setSingleStep(0.5), length_->setKeyboardTracking(false), length_->setSuffix(" s"), length_->setFixedWidth(84);
  length_->setToolTip(i18n::tr("srf-simulator.editor.about_length"));
  repeat_ = new QComboBox;
  repeat_->setObjectName("repeat"), repeat_->setPlaceholderText("…");
  for (const char* text : {i18n::tr_later("srf-simulator.editor.play_once"), i18n::tr_later("srf-simulator.editor.play_on"), i18n::tr_later("srf-simulator.editor.play_back")}) repeat_->addItem(i18n::tr(text));
  repeat_->setFocusPolicy(Qt::StrongFocus), repeat_->setFixedWidth(104);
  auto* bar = new QHBoxLayout;
  bar->setSpacing(4);
  for (QWidget* one : std::initializer_list<QWidget*>{record_, back, before, play_, after, add, curve, clock_}) bar->addWidget(one);
  clock_->setMinimumWidth(62), bar->addStretch();
  bar->addWidget(new QLabel(i18n::tr("srf-simulator.editor.length"))), bar->addWidget(length_), bar->addWidget(repeat_);

  sheet_ = new QWidget;
  sheet_->setObjectName("sheet"), sheet_->setMouseTracking(true), sheet_->setFocusPolicy(Qt::ClickFocus), sheet_->installEventFilter(this);
  sheet_->setToolTip(i18n::tr("srf-simulator.editor.about_timeline"));
  body_ = new QWidget;
  auto* column = new QVBoxLayout(body_);
  column->setContentsMargins(0, 0, 0, 0), column->setSpacing(4);
  rows_ = new QGridLayout;
  rows_->setSpacing(0), rows_->setColumnStretch(2, 1);
  column->addLayout(bar), column->addLayout(rows_);
  auto* whole = new QVBoxLayout(this);
  whole->setContentsMargins(8, 5, 8, 6), whole->setSpacing(0);
  whole->addWidget(start_), whole->addWidget(body_);

  connect(record_, &QToolButton::clicked, this, [this](bool on) { on ? go(now_.value_or(0.0)) : stop(); });
  connect(play_, &QToolButton::toggled, this, [this](bool on) {
    play_->setText(on ? "⏸" : "▶");
    emit played(on);
    if (!on && now_) go(*now_);
  });
  connect(back, &QToolButton::clicked, this, [this] { go(0.0); });
  connect(before, &QToolButton::clicked, this, [this] { jump(-1); });
  connect(after, &QToolButton::clicked, this, [this] { jump(1); });
  connect(add, &QToolButton::clicked, this, [this] { press(Qt::Key_K, {}); });
  const auto set = [this](const char* field, const Json& to, const std::string& tag) {
    Keys at = at_;
    at.insert(at.end(), {"animation", field});
    try {
      documents_.set(path_, at, to, tag);
    } catch (const std::exception& error) {
      emit failed(QString::fromStdString(i18n::local_message(error)));
    }
  };
  connect(curve, &QToolButton::clicked, this, [this] { ease(now_.value_or(0.0)); });
  connect(curve_, &Curve::picked, this, [this](const QString& name, bool dragging) {
    if (!dragging) curve_tag_ = "curve " + std::to_string(edits_++);
    set_curve(name.toStdString(), curve_tag_);
  });
  connect(curve_, &Curve::everywhere, this, [this, set] {  // 전체의 것으로 적고, 키마다 적은 것은 뺀다
    const auto on = std::find_if(keys_.begin(), keys_.end(), [&](const Key& key) { return eased_ && ms(key.time) == ms(*eased_); });
    const std::string name = on != keys_.end() && !on->easing.empty() ? on->easing : easing_, tag = "curve " + std::to_string(edits_++);
    auto keys = keys_;
    for (auto& key : keys) key.easing.clear();
    write(std::move(keys), duration_, tag);
    set("timing_function", Json(name), tag);
  });
  connect(curve_, &Curve::closed, this, [this] { eased_.reset(), sheet_->update(); });
  connect(length_, &QDoubleSpinBox::valueChanged, this, [this](double seconds) {  // 통째로 늘이고 줄인다
    auto keys = keys_;
    for (auto& key : keys) key.time *= seconds / duration_;
    marked_.clear();
    write(keys, seconds, "length");
  });
  connect(repeat_, &QComboBox::activated, this, [this, set](int which) {
    const std::string tag = "repeat " + std::to_string(edits_++);
    set("iteration_count", which == 0 ? Json(1.0) : Json("infinite"), tag), set("direction", Json(which == 2 ? "alternate" : "normal"), tag);
  });
  connect(&documents_, &Documents::changed, this, &Timeline::refresh);
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });
  hide();
}

void Timeline::show_node(const std::string& path, const Keys& at, bool movable) {
  if (path != path_ || at != at_) stop(), marked_.clear();
  path_ = path, at_ = at, movable_ = movable;
  refresh();
}

void Timeline::stop() {
  now_.reset();  // 먼저: 멈춘 자리에 서지 않게
  play_->setChecked(false);
  record_->setChecked(false);
  show_values();
  emit held(std::nullopt);
}

void Timeline::go(double seconds) {
  if (keys_.empty()) return;
  now_ = std::max(0.0, seconds);
  if (play_->isChecked()) return play_->setChecked(false);  // 멈추며 다시 온다
  record_->setChecked(true);
  show_values();
  emit held(std::min(1.0, *now_ / duration_));
}

void Timeline::progress(double progress) {
  if (!play_->isChecked()) return;
  now_ = progress * duration_;
  show_values();
}

Keys Timeline::in(const std::string& key) const {
  Keys out = at_;
  out.insert(out.end(), {"animation", "keyframes", key});
  return out;
}

void Timeline::refresh() {
  if (writing_ || drag_ == Drag::Keys) return;
  Json found, whole;
  try {
    if (!path_.empty()) found = documents_.shown(path_, at_), whole = documents_.shown(path_, object_of(at_));
  } catch (const std::exception&) {
    return;  // 읽히지 않는 글: 화면이 까닭을 말한다
  }
  const Json& object = found;  // 읽기만: 없는 칸이 생기지 않게
  const Json &animation = object["animation"], &fixed = std::as_const(whole)["joint"];
  const std::string joint = fixed["type"].as_string();
  const bool jointed = !joint.empty() && joint != "fixed" && joint != "floating";
  slides_ = joint == "prismatic", base_ = fixed["position"].as_double();
  duration_ = std::max(1e-3, animation["duration"].as_double(1.0));
  easing_ = animation["timing_function"].is_string() ? animation["timing_function"].as_string() : "ease";
  keys_.clear();
  for (const auto& [name, written] : animation["keyframes"].as_object()) {
    if (written.is_null()) continue;
    Key key{at_of(name) * duration_, {}};
    if (written["timing_function"].is_string()) key.easing = written["timing_function"].as_string();
    if (const Json& number = written.is_object() ? written["position"] : written; jointed && number.is_number()) key.values[""] = number.as_double();
    if (!jointed) for (const auto& [track, number] : written.as_object()) if (number.is_number()) key.values[track] = number.as_double();
    keys_.push_back(key);
  }
  std::sort(keys_.begin(), keys_.end(), [](const Key& a, const Key& b) { return a.time < b.time; });
  setVisible(!keys_.empty() || movable_);
  body_->setVisible(!keys_.empty()), start_->setVisible(keys_.empty());
  std::erase_if(marked_, [&](const Mark& mark) { return std::none_of(keys_.begin(), keys_.end(), [&](const Key& key) { return ms(key.time) == mark.first && key.values.count(mark.second) > 0; }); });

  if (const auto tracks = jointed ? std::vector<std::string>{""} : kPose; tracks != tracks_ || boxes_.empty()) {
    tracks_ = tracks;
    rows_->removeWidget(sheet_);
    while (auto* item = rows_->takeAt(0)) {
      if (item->widget() != nullptr) item->widget()->hide(), item->widget()->deleteLater();
      delete item;
    }
    boxes_.clear();
    const auto label = [&](int row, const QString& text, const QColor& color, double height) {
      auto* out = new QLabel(text);
      out->setFixedHeight(static_cast<int>(height)), out->setStyleSheet(QString("color: %1; padding-right: 6px;").arg(color.name()));
      rows_->addWidget(out, row, 0);
    };
    label(0, {}, Qt::white, kRuler);
    label(1, i18n::tr("srf-simulator.editor.all_keys"), QColor(200, 203, 210), kRow);
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      const std::string track = tracks_[i];
      const bool round = turns(track, slides_);
      label(static_cast<int>(i) + 2, track.empty() ? QString(i18n::tr("srf-simulator.editor.track_joint")) : QString(i18n::tr(i < 3 ? "srf-simulator.editor.track_place" : "srf-simulator.editor.track_turn")) + " " + "XYZ"[i % 3], color_of(track).lighter(125), kRow);
      auto* box = new QDoubleSpinBox;
      box->setObjectName(QString::fromStdString("track_" + track));
      box->setRange(-1e5, 1e5), box->setDecimals(round ? 1 : 3), box->setSingleStep(round ? 5.0 : 0.05), box->setSuffix(round ? "°" : " m");
      box->setKeyboardTracking(false), box->setButtonSymbols(QAbstractSpinBox::NoButtons), box->setFixedSize(84, static_cast<int>(kRow) - 2);
      box->setStyleSheet("padding: 0px 4px;"), box->setToolTip(i18n::tr("srf-simulator.editor.about_track"));
      connect(box, &QDoubleSpinBox::valueChanged, this, [this, track, round](double typed) {
        if (!now_ || play_->isChecked()) go(now_.value_or(0.0));
        record({{track, round ? typed * M_PI / 180.0 : typed}}, "typed " + track + std::to_string(ms(*now_)));
      });
      rows_->addWidget(box, static_cast<int>(i) + 2, 1);
      boxes_.push_back(box);
    }
    sheet_->setFixedHeight(static_cast<int>(kRuler + kRow * static_cast<double>(tracks_.size() + 1)));
    rows_->addWidget(sheet_, 0, 2, static_cast<int>(tracks_.size()) + 2, 1);
    sheet_->show();
  }
  if (drag_ == Drag::None) view_ = std::max(duration_, keys_.empty() ? 0.0 : keys_.back().time) * 1.25;
  const QSignalBlocker a(length_), b(repeat_);
  length_->setValue(duration_);
  const Json &times = animation["iteration_count"], &direction = animation["direction"];
  const bool on = times.is_string(), straight = direction.is_null() || direction.as_string() == "normal";
  repeat_->setCurrentIndex(!on && straight && times.as_double(1.0) == 1.0 ? 0 : on && straight ? 1 : on && direction.as_string() == "alternate" ? 2 : -1);
  if (keys_.empty()) {
    if (now_) stop();
  } else if (starting_) {
    go(0.0);
  } else if (now_ && !play_->isChecked()) {
    emit held(std::min(1.0, *now_ / duration_));
  }
  show_values();
}

AnimationConfig Timeline::config() const {
  AnimationConfig out;
  const auto known = [](const std::string& name) { return AnimationConfig::eased(name, 0.0) ? name : std::string(); };
  if (!known(easing_).empty()) out.timing_function = easing_;
  for (const auto& key : keys_) out.keyframes.push_back({key.time / duration_, key.values, known(key.easing)});
  return out;
}

double Timeline::value(const std::string& track, double time) const { return config().value(track, track.empty() ? base_ : 0.0, std::min(1.0, time / duration_)); }

void Timeline::show_values() {  // 막대가 선 순간의 값. 각은 도로 보인다
  clock_->setText(QString("  %1 s").arg(now_.value_or(0.0), 0, 'f', 2));
  sheet_->update();
  if (keys_.empty()) return;
  for (std::size_t i = 0; i < boxes_.size(); ++i) {
    const QSignalBlocker quiet(boxes_[i]);
    boxes_[i]->setValue(value(tracks_[i], now_.value_or(0.0)) / (turns(tracks_[i], slides_) ? M_PI / 180.0 : 1.0));
  }
}

// 키를 통째로 다시 적는다 (되돌리기 한 번). 바뀐 것만 문서에 닿는다: 물려받은 키는 그대로 남는다
void Timeline::write(std::vector<Key> keys, double duration, const std::string& tag) {
  std::erase_if(keys, [](const Key& key) { return key.values.empty(); });
  std::sort(keys.begin(), keys.end(), [](const Key& a, const Key& b) { return a.time < b.time; });
  Keys animation = at_;
  animation.push_back("animation");
  writing_ = true;
  try {
    if (keys.empty()) {
      documents_.remove(path_, animation, tag);
    } else {
      const Json old = documents_.shown(path_, animation);
      std::set<std::string> kept;
      for (const auto& key : keys) {
        const std::string name = name_of(key.time / duration);
        kept.insert(name);
        const Json& was = old["keyframes"][name];
        Json next = Json::object();
        const bool plain = key.easing.empty();
        for (const auto& [track, number] : key.values) (!track.empty() ? next[track] : plain ? next : next["position"]) = Json(rounded(number));
        if (!plain) next["timing_function"] = Json(key.easing);
        if (next.dump() != was.dump()) documents_.set(path_, in(name), next, tag);
        for (const auto& [track, number] : was.as_object()) {  // 물려받은 줄 · 곡선은 따로 빼야 없어진다
          if (number.is_null() || !next.is_object() || next.contains(track) || documents_.shown(path_, in(name))[track].is_null()) continue;
          Keys gone = in(name);
          gone.push_back(track);
          documents_.remove(path_, gone, tag);
        }
      }
      for (const auto& [name, written] : old["keyframes"].as_object()) if (!written.is_null() && kept.count(name) == 0) documents_.remove(path_, in(name), tag);
      if (std::fabs(duration - old["duration"].as_double(1.0)) > 1e-9) {
        Keys length = animation;
        length.push_back("duration");
        documents_.set(path_, length, Json(rounded(duration)), tag);
      }
    }
  } catch (const std::exception& error) {
    emit failed(QString::fromStdString(i18n::local_message(error)));
  }
  writing_ = false;
  refresh();
}

void Timeline::record(const std::map<std::string, double>& values, const std::string& tag) {
  if (!now_ || values.empty()) return;
  auto keys = keys_;
  auto at = std::find_if(keys.begin(), keys.end(), [&](const Key& key) { return std::fabs(key.time - *now_) < 0.002; });
  if (at == keys.end()) at = keys.insert(keys.end(), Key{*now_, {}});
  for (const auto& [track, number] : values) at->values[track] = number;
  write(std::move(keys), std::max(duration_, *now_), tag.empty() ? "key " + std::to_string(edits_++) : tag);  // 끝 너머에 적으면 길어진다
}

void Timeline::add_key(double time, const std::vector<std::string>& tracks) {  // 그 순간의 값 그대로
  std::map<std::string, double> values;
  for (const auto& track : tracks) values[track] = value(track, time);
  go(time);
  record(values);
}

void Timeline::remove_marked() {
  if (marked_.empty()) return;
  auto keys = keys_;
  for (auto& key : keys) std::erase_if(key.values, [&](const auto& one) { return marked_.count({ms(key.time), one.first}) > 0; });
  write(std::move(keys), duration_, "remove " + std::to_string(edits_++));
}

void Timeline::copy() {
  if (marked_.empty()) return;
  copied_.clear();
  for (Key key : keys_) {
    std::erase_if(key.values, [&](const auto& one) { return marked_.count({ms(key.time), one.first}) == 0; });
    if (!key.values.empty()) copied_.push_back(key);
  }
}

void Timeline::paste() {  // 처음 것이 막대의 순간에 오게
  if (copied_.empty() || !now_) return;
  const double shift = *now_ - copied_.front().time;
  auto keys = keys_;
  double last = duration_;
  std::set<Mark> marks;
  for (Key one : copied_) {
    std::erase_if(one.values, [&](const auto& value) { return std::find(tracks_.begin(), tracks_.end(), value.first) == tracks_.end(); });  // 관절의 것을 자리에 붙일 수는 없다
    if (one.values.empty()) continue;
    one.time += shift;
    const Key& at = join(keys, one);
    last = std::max(last, at.time);
    for (const auto& [track, _] : one.values) marks.insert({ms(at.time), track});
  }
  marked_ = marks;
  write(std::move(keys), last, "paste " + std::to_string(edits_++));
}

Timeline::Key& Timeline::join(std::vector<Key>& keys, const Key& one) {
  auto at = std::find_if(keys.begin(), keys.end(), [&](const Key& key) { return std::fabs(key.time - one.time) < 0.002; });
  if (at == keys.end()) return *keys.insert(keys.end(), one);
  for (const auto& [track, number] : one.values) at->values[track] = number;
  if (at->easing.empty()) at->easing = one.easing;
  return *at;
}

void Timeline::ease(double time) {
  if (keys_.empty()) return;
  double from = 0.0, to = duration_;  // 이 순간이 든 구간
  for (const auto& key : keys_) {
    if (key.time <= time + 0.002) from = key.time;
    else to = std::min(to, key.time);
  }
  if (from > duration_ - 0.002) {  // 끝의 키에서는 그 앞 구간
    to = from, from = 0.0;
    for (const auto& key : keys_) if (key.time < to - 0.002) from = key.time;
  }
  const auto on = std::find_if(keys_.begin(), keys_.end(), [&](const Key& key) { return ms(key.time) == ms(from); });
  curve_tag_ = "curve " + std::to_string(edits_++);
  curve_->open(sheet_->mapToGlobal(QPoint(static_cast<int>(x_of((from + to) / 2.0)), 0)),
               QString("%1   %2 s → %3 s").arg(i18n::tr("srf-simulator.field.timing_function")).arg(from, 0, 'g', 4).arg(to, 0, 'g', 4), on != keys_.end() && !on->easing.empty() ? on->easing : easing_);
  eased_ = from;
  sheet_->update();
}

void Timeline::set_curve(const std::string& name, const std::string& tag) {
  if (!eased_) return;
  auto keys = keys_;
  auto on = std::find_if(keys.begin(), keys.end(), [&](const Key& key) { return ms(key.time) == ms(*eased_); });
  if (on == keys.end()) {  // 안 적은 처음: 원래 자리를 적어야 곡선을 달 수 있다
    Key first{*eased_, {}};
    for (const auto& key : keys) for (const auto& [track, _] : key.values) first.values[track] = value(track, *eased_);
    on = keys.insert(keys.end(), first);
  }
  on->easing = name;
  write(std::move(keys), duration_, tag);
}

void Timeline::jump(int way) {
  const double now = now_.value_or(0.0);
  std::optional<double> to;
  for (const auto& key : keys_) if (way > 0 ? key.time > now + 0.002 && !to : key.time < now - 0.002) to = key.time;
  go(to.value_or(way > 0 ? duration_ : 0.0));
}

void Timeline::press(int key, Qt::KeyboardModifiers with) {
  const double step = duration_ < 1.0 ? 0.01 : 0.05;
  if (key == Qt::Key_Space) play_->setChecked(!play_->isChecked());
  else if (key == Qt::Key_Escape) stop();
  else if (key == Qt::Key_Delete || key == Qt::Key_Backspace) remove_marked();
  else if (key == Qt::Key_C) copy();
  else if (key == Qt::Key_V) paste();
  else if (key == Qt::Key_Left || key == Qt::Key_Right) (with & Qt::ShiftModifier) ? jump(key == Qt::Key_Left ? -1 : 1) : go(snapped(now_.value_or(0.0) + (key == Qt::Key_Left ? -step : step)));
  else if (key == Qt::Key_K) {
    std::vector<std::string> used;
    for (const auto& track : tracks_) if (std::any_of(keys_.begin(), keys_.end(), [&](const Key& one) { return one.values.count(track) > 0; })) used.push_back(track);
    add_key(now_.value_or(0.0), used);
  }
}

double Timeline::snapped(double time) const {
  const double step = duration_ < 1.0 ? 0.01 : 0.05;
  return std::max(0.0, std::round(time / step) * step);
}
double Timeline::x_of(double time) const { return kSide + time / view_ * (sheet_->width() - 2.0 * kSide); }
double Timeline::time_at(double x) const { return std::clamp((x - kSide) / std::max(1.0, sheet_->width() - 2.0 * kSide), 0.0, 1.0) * view_; }

std::optional<Timeline::Mark> Timeline::hit(const QPointF& at) const {
  const int row = static_cast<int>(std::floor((at.y() - kRuler) / kRow));
  if (at.y() < kRuler || row > static_cast<int>(tracks_.size())) return std::nullopt;
  const std::string track = row == 0 ? "*" : tracks_[static_cast<std::size_t>(row - 1)];
  std::optional<Mark> out;
  double best = 9.0;
  for (const auto& key : keys_) {
    if (row > 0 && key.values.count(track) == 0) continue;
    if (const double off = std::fabs(x_of(key.time) - at.x()); off < best) best = off, out = Mark{ms(key.time), track};
  }
  return out;
}

std::set<Timeline::Mark> Timeline::all_of(const Mark& mark) const {
  if (mark.second != "*") return {mark};
  std::set<Mark> out;
  for (const auto& key : keys_) if (ms(key.time) == mark.first) for (const auto& [track, _] : key.values) out.insert({mark.first, track});
  return out;
}

bool Timeline::eventFilter(QObject* watched, QEvent* event) {
  if (watched != sheet_) return QWidget::eventFilter(watched, event);
  switch (event->type()) {
    case QEvent::Paint: paint(); return true;
    case QEvent::MouseButtonPress:
    case QEvent::MouseMove:
    case QEvent::MouseButtonRelease:
    case QEvent::MouseButtonDblClick: return mouse(*static_cast<QMouseEvent*>(event), event->type());
    case QEvent::ShortcutOverride:
    case QEvent::KeyPress: {
      const auto* key = static_cast<QKeyEvent*>(event);
      const bool command = key->modifiers() & Qt::ControlModifier;
      const bool mine = command ? key->key() == Qt::Key_C || key->key() == Qt::Key_V : key->key() == Qt::Key_Space || key->key() == Qt::Key_Escape || key->key() == Qt::Key_Delete || key->key() == Qt::Key_Backspace || key->key() == Qt::Key_Left || key->key() == Qt::Key_Right || key->key() == Qt::Key_K;
      if (!mine) return false;
      event->accept();
      if (event->type() == QEvent::KeyPress) press(key->key(), key->modifiers());
      return true;
    }
    default: return false;
  }
}

bool Timeline::mouse(const QMouseEvent& event, QEvent::Type type) {
  const QPointF at = event.position();
  const double time = time_at(at.x());
  const int row = static_cast<int>(std::floor((at.y() - kRuler) / kRow));
  if (type == QEvent::MouseButtonDblClick || (type == QEvent::MouseButtonPress && event.button() == Qt::RightButton)) {
    const auto on = hit(at);
    if (event.button() == Qt::RightButton) {
      if (on && marked_.count(*all_of(*on).begin()) == 0) marked_ = all_of(*on);
      sheet_->update();
      menu(event.globalPosition().toPoint(), snapped(time), row);
    } else if (!on && row >= 0) {
      drag_ = Drag::None;
      if (row > 0) add_key(snapped(time), {tracks_[static_cast<std::size_t>(row - 1)]});
      else go(snapped(time)), press(Qt::Key_K, {});
    }
    return true;
  }
  if (type == QEvent::MouseButtonPress && event.button() == Qt::LeftButton) {
    from_ = to_ = at;
    if (at.y() < kRuler) {
      drag_ = Drag::Head;
      go(snapped(time));
    } else if (const auto on = hit(at)) {
      const auto marks = all_of(*on);
      const bool already = std::all_of(marks.begin(), marks.end(), [&](const Mark& mark) { return marked_.count(mark) > 0; });
      if (event.modifiers() & Qt::ShiftModifier) {
        for (const auto& mark : marks) already ? (void)marked_.erase(mark) : (void)marked_.insert(mark);
        drag_ = Drag::None;
      } else {
        if (!already) marked_ = marks;
        drag_ = Drag::Keys, before_ = keys_, before_marks_ = marked_, grabbed_ = static_cast<double>(on->first) / 1000.0;
        for (const auto& key : keys_) if (ms(key.time) == on->first) go(key.time);
      }
    } else {
      drag_ = Drag::Box;
      if (!(event.modifiers() & Qt::ShiftModifier)) marked_.clear();
      before_marks_ = marked_;
    }
    sheet_->update();
  } else if (type == QEvent::MouseMove && (event.buttons() & Qt::LeftButton)) {
    to_ = at;
    if (drag_ == Drag::Head) {
      go(snapped(time));
    } else if (drag_ == Drag::Keys && (std::fabs(at.x() - from_.x()) > 3.0 || marked_ != before_marks_)) {
      double first = 1e9;
      for (const auto& [when, _] : before_marks_) first = std::min(first, static_cast<double>(when) / 1000.0);
      const double by = std::max(-first, snapped(grabbed_ + time_at(at.x()) - time_at(from_.x())) - grabbed_);
      keys_.clear(), marked_.clear();
      for (Key key : before_) {
        std::erase_if(key.values, [&](const auto& one) { return before_marks_.count({ms(key.time), one.first}) > 0; });
        if (!key.values.empty()) keys_.push_back(key);
      }
      for (const auto& key : before_) {
        Key moved{key.time + by, {}, key.easing};
        for (const auto& [track, number] : key.values) if (before_marks_.count({ms(key.time), track}) > 0) moved.values[track] = number;
        if (moved.values.empty()) continue;
        const Key& place = join(keys_, moved);
        for (const auto& [track, _] : moved.values) marked_.insert({ms(place.time), track});
      }
      std::sort(keys_.begin(), keys_.end(), [](const Key& a, const Key& b) { return a.time < b.time; });
      now_ = grabbed_ + by;
      clock_->setText(QString("  %1 s").arg(*now_, 0, 'f', 2));
      sheet_->update();
    } else if (drag_ == Drag::Box) {
      marked_ = before_marks_;
      const QRectF box = QRectF(from_, to_).normalized();
      for (const auto& key : keys_)
        for (std::size_t i = 0; i < tracks_.size(); ++i)
          if (key.values.count(tracks_[i]) > 0 && box.contains(QPointF(x_of(key.time), kRuler + kRow * (static_cast<double>(i) + 1.5)))) marked_.insert({ms(key.time), tracks_[i]});
      sheet_->update();
    }
  } else if (type == QEvent::MouseButtonRelease && event.button() == Qt::LeftButton) {
    const Drag was = std::exchange(drag_, Drag::None);
    if (was == Drag::Keys && marked_ != before_marks_) write(keys_, std::max(duration_, keys_.back().time), "drag " + std::to_string(edits_++));
    else if (was == Drag::Box && (to_ - from_).manhattanLength() < 4.0) row == 0 && time < duration_ ? ease(time) : go(snapped(time));  // 맨 윗줄의 곡선
    else if (was != Drag::None) refresh();
    sheet_->update();
  }
  return true;
}

void Timeline::menu(const QPoint& at, double time, int row) {
  QMenu menu;
  const auto on = !marked_.empty();
  menu.addAction(i18n::tr("srf-simulator.editor.add_key"), this, [this, time, row] {
    if (row > 0) add_key(time, {tracks_[static_cast<std::size_t>(row - 1)]});
    else go(time), press(Qt::Key_K, {});
  });
  menu.addAction(i18n::tr("srf-simulator.editor.copy_keys"), this, &Timeline::copy)->setEnabled(on);
  menu.addAction(i18n::tr("srf-simulator.editor.paste_keys"), this, [this, time] { go(time), paste(); })->setEnabled(!copied_.empty());
  menu.addAction(QString(i18n::tr("srf-simulator.field.timing_function")) + "…", this, [this, time] { ease(time); });
  menu.addSeparator();
  menu.addAction(i18n::tr("srf-simulator.editor.remove"), this, &Timeline::remove_marked)->setEnabled(on);
  menu.exec(at);
}

void Timeline::paint() {
  QPainter painter(sheet_);
  painter.setRenderHint(QPainter::Antialiasing);
  const double height = sheet_->height(), end = x_of(duration_);
  painter.fillRect(sheet_->rect(), QColor(30, 31, 34));
  for (std::size_t i = 0; i <= tracks_.size(); i += 2) painter.fillRect(QRectF(0.0, kRuler + kRow * static_cast<double>(i), sheet_->width(), kRow), QColor(37, 39, 43));
  QFont small = font();
  small.setPointSizeF(9.5);
  painter.setFont(small);
  double step = 0.01;  // 눈금: 글자가 겹치지 않는 가장 촘촘한 것
  for (const double one : {0.05, 0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0, 30.0, 60.0, 300.0, 600.0}) if (x_of(step) - x_of(0.0) < 46.0) step = one;
  for (double time = 0.0; time <= view_ + 1e-9; time += step) {
    const double x = x_of(time);
    painter.setPen(QPen(QColor(56, 59, 65), 1.0));
    painter.drawLine(QPointF(x, kRuler - 5.0), QPointF(x, height));
    painter.setPen(QColor(150, 154, 163));
    painter.drawText(QRectF(x - 30.0, 0.0, 60.0, kRuler - 5.0), Qt::AlignCenter, QString::number(time, 'g', 4) + "s");
  }
  painter.fillRect(QRectF(end, kRuler, sheet_->width() - end, height - kRuler), QColor(0, 0, 0, 90));  // 끝 너머
  painter.setPen(QPen(QColor(120, 124, 133), 1.6));
  painter.drawLine(QPointF(end, 4.0), QPointF(end, height));

  const auto diamond = [&](double x, double y, double r, const QColor& fill, const QColor& edge) {
    painter.setPen(QPen(edge, 1.5)), painter.setBrush(fill);
    painter.drawPolygon(QPolygonF{QPointF(x, y - r), QPointF(x + r, y), QPointF(x, y + r), QPointF(x - r, y)});
  };
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    const std::string& track = tracks_[i];
    const double y = kRuler + kRow * (static_cast<double>(i) + 1.5);
    const QColor color = color_of(track);
    std::vector<std::pair<double, double>> line;
    for (const auto& key : keys_) if (const auto found = key.values.find(track); found != key.values.end()) line.emplace_back(key.time, found->second);
    if (line.empty()) continue;
    const double base = track.empty() ? base_ : 0.0;
    const bool no_start = line.front().first > 0.002, no_end = line.back().first < duration_ - 0.002;
    if (no_start) line.insert(line.begin(), {0.0, base});
    if (no_end) line.emplace_back(duration_, base);
    for (std::size_t k = 0; k + 1 < line.size(); ++k) {  // 값이 바뀌는 동안은 굵게
      const bool moves = std::fabs(line[k].second - line[k + 1].second) > 1e-9;
      painter.setPen(QPen(moves ? color.darker(115) : QColor(74, 77, 84), moves ? 5.0 : 1.5, Qt::SolidLine, Qt::FlatCap));
      painter.drawLine(QPointF(x_of(line[k].first), y), QPointF(x_of(line[k + 1].first), y));
    }
    if (no_start) diamond(x_of(0.0), y, 4.5, QColor(30, 31, 34), QColor(130, 134, 143));
    if (no_end) diamond(end, y, 4.5, QColor(30, 31, 34), QColor(130, 134, 143));
    for (const auto& key : keys_) if (key.values.count(track) > 0) diamond(x_of(key.time), y, 6.0, marked_.count({ms(key.time), track}) > 0 ? kChosen : color, QColor(20, 22, 26));
  }
  std::vector<std::pair<double, std::string>> parts;  // 맨 윗줄: 키 사이의 속도 곡선. 누르면 고친다
  if (!keys_.empty() && keys_.front().time > 0.002) parts.emplace_back(0.0, "");
  for (const auto& key : keys_) parts.emplace_back(key.time, key.easing);
  if (!keys_.empty() && keys_.back().time < duration_ - 0.002) parts.emplace_back(duration_, "");
  for (std::size_t i = 0; i + 1 < parts.size(); ++i) {
    const QRectF box(QPointF(x_of(parts[i].first) + 9.0, kRuler + 4.0), QPointF(x_of(parts[i + 1].first) - 9.0, kRuler + kRow - 4.0));
    if (box.width() < 6.0) continue;
    const bool open = eased_ && ms(*eased_) == ms(parts[i].first);
    if (open) painter.fillRect(box.adjusted(-2.0, -3.0, 2.0, 3.0), QColor(255, 214, 60, 45));
    painter.setPen(QPen(open ? kChosen : parts[i].second.empty() ? QColor(120, 124, 133) : QColor(225, 200, 110), 1.6));
    draw_curve(painter, box, parts[i].second.empty() ? easing_ : parts[i].second);
  }
  for (const auto& key : keys_) {
    const auto marks = all_of({ms(key.time), "*"});
    const bool chosen = std::all_of(marks.begin(), marks.end(), [&](const Mark& mark) { return marked_.count(mark) > 0; });
    diamond(x_of(key.time), kRuler + kRow * 0.5, 6.5, chosen ? kChosen : QColor(215, 218, 224), QColor(20, 22, 26));
  }
  if (drag_ == Drag::Box) {
    painter.setPen(QPen(kChosen, 1.0, Qt::DashLine)), painter.setBrush(QColor(255, 214, 60, 30));
    painter.drawRect(QRectF(from_, to_).normalized());
  }
  if (now_) {
    const double x = x_of(*now_);
    painter.setPen(QPen(kHead, 1.8));
    painter.drawLine(QPointF(x, 6.0), QPointF(x, height));
    painter.setPen(Qt::NoPen), painter.setBrush(kHead);
    painter.drawPolygon(QPolygonF{QPointF(x - 6.5, 3.0), QPointF(x + 6.5, 3.0), QPointF(x + 6.5, 12.0), QPointF(x, 19.0), QPointF(x - 6.5, 12.0)});
  }
}

}  // namespace srf_simulator::editor
