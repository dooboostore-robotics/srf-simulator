#include "inspector.hpp"

#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMouseEvent>
#include <QPushButton>
#include <QScrollBar>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>

#include "connect.hpp"
#include "srf_simulator/config/seed.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/yaml.hpp"

namespace srf_simulator::editor {

namespace i18n = srf_engine::i18n;
namespace yaml = srf_engine::yaml;
using srf_engine::Json;

namespace {
QString qt(const std::string& text) { return QString::fromStdString(text); }

// 숫자 칸: 뒤의 0 을 안 보이고, 굴리다가 지나가는 휠에 바뀌지 않는다
class Number : public QDoubleSpinBox {
 public:
  explicit Number(std::function<void(double)> done) {
    setDecimals(6), setRange(-1e9, 1e9);
    setStepType(QAbstractSpinBox::AdaptiveDecimalStepType);
    setButtonSymbols(QAbstractSpinBox::NoButtons);
    setKeyboardTracking(false);
    setFocusPolicy(Qt::StrongFocus);
    setMinimumWidth(40);
    setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);  // 줄 너비를 나눠 갖는다
    connect(this, &QDoubleSpinBox::valueChanged, this, [done = std::move(done)](double value) { done(value); });
  }
  void show_value(double value) {
    if (value == this->value()) return;
    const QSignalBlocker quiet(this);
    setValue(value);
  }
  QString textFromValue(double value) const override { return locale().toString(value, 'g', 6).remove(locale().groupSeparator()); }
  void wheelEvent(QWheelEvent* event) override {
    if (hasFocus()) QDoubleSpinBox::wheelEvent(event);
    else event->ignore();
  }
};

// 숫자 칸의 이름표: 좌우로 끌면 값이 바뀐다
class Scrub : public QLabel {
 public:
  Scrub(const QString& text, const QColor& color, Number* number) : QLabel(text), number_(number) {
    setCursor(Qt::SizeHorCursor);
    setAlignment(Qt::AlignCenter);
    setFixedWidth(14);
    setStyleSheet(QString("color: %1; font-weight: bold;").arg(color.name()));
  }
  void mousePressEvent(QMouseEvent* event) override { last_ = event->globalPosition().x(); }
  void mouseMoveEvent(QMouseEvent* event) override {
    const double x = event->globalPosition().x(), step = std::max(std::fabs(number_->value()), 1.0) * 0.005;
    number_->setValue(std::round((number_->value() + (x - last_) * step) * 1000.0) / 1000.0);
    last_ = x;
  }

 private:
  Number* number_;
  double last_ = 0.0;
};

const QColor kAxis[3] = {{236, 92, 92}, {92, 200, 110}, {104, 150, 255}};

bool is_color(const std::string& name, const Json& value) {
  return (name == "color" || name == "sky" || name == "background" || name == "ground") && value.is_array() && value.as_array().size() == 3;
}
bool numbers(const Json& value) {
  const auto& list = value.as_array();
  return value.is_array() && !list.empty() && list.size() <= 3 && std::all_of(list.begin(), list.end(), [](const Json& one) { return one.is_number(); });
}

std::string line_of(const Json& value) {  // 한 줄 YAML
  if (value.is_string()) return value.as_string();
  if (value.is_array() || value.is_object()) {
    std::string out = value.is_array() ? "[" : "{";
    for (const auto& one : value.as_array()) out += (out.size() > 1 ? ", " : "") + line_of(one);
    for (const auto& [key, one] : value.as_object()) out += (out.size() > 1 ? ", " : "") + key + ": " + line_of(one);
    return out + (value.is_array() ? "]" : "}");
  }
  return value.dump();
}

std::string kinds_of(const Json& node) {  // 칸들의 이름과 종류
  std::string out;
  for (const auto& [key, value] : node.as_object()) {
    if (value.is_null() || names_things(key)) continue;
    out += key + (value.is_object() ? "{" + (key == "pose" ? "" : kinds_of(value)) + "}" : numbers(value) ? "#" + std::to_string(value.as_array().size()) : value.is_number() ? "n" : value.is_bool() ? "b" : "s") + " ";
  }
  return out;
}

// 속성 창의 묶음
const std::vector<std::pair<const char*, std::set<std::string>>>& groups() {
  using i18n::tr_later;
  static const std::vector<std::pair<const char*, std::set<std::string>>> out{
      {tr_later("srf-simulator.editor.group_shape"), {"shape", "size", "radius", "height", "mesh", "scale", "urdf"}},
      {tr_later("srf-simulator.editor.group_look"), {"color", "texture", "texture_size", "gloss", "roughness", "metallic", "opacity", "contrast", "emission", "visible", "overhead", "contact_shadow", "seed"}},
      {tr_later("srf-simulator.editor.group_physics"), {"body_type", "mass", "density", "friction", "torsional_friction", "rolling_friction", "grip_friction", "restitution", "contact_time", "collides", "articulated", "gravity"}},
      {tr_later("srf-simulator.editor.group_sensors"), {"sensed", "scanned"}}};
  return out;
}
}  // namespace

Inspector::Inspector(Documents& documents, Whole whole, QWidget* parent) : QScrollArea(parent), documents_(documents), whole_(whole) {
  setWidgetResizable(true);
  setFrameShape(QFrame::NoFrame);
  setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  setMinimumWidth(340);
  connect(&documents_, &Documents::changed, this, &Inspector::refresh);
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });
}

void Inspector::show_node(const std::string& path, const Keys& at, const QString& note) {
  if (path == path_ && at == at_ && note == note_) return;
  path_ = path, at_ = at, note_ = note, kinds_ = "?";
  refresh();
}

void Inspector::refresh() {
  if (path_.empty()) return;
  Json node;
  try {
    node = documents_.shown(path_, at_);
  } catch (const std::exception&) {
    return;  // 읽히지 않는 글: 화면이 까닭을 말한다
  }
  std::string choices;
  for (const auto& name : Documents::shapes_of(node)) choices += name + "|";
  if (const std::string kinds = kinds_of(node) + choices; kinds != kinds_) {
    kinds_ = kinds;
    build(node);
  }
  Json written;
  try {
    written = documents_.written(path_);
  } catch (const std::exception&) {
    return;
  }
  for (const auto& row : rows_) {
    row.show(Documents::at(node, Keys(row.at.begin() + static_cast<std::ptrdiff_t>(at_.size()), row.at.end())));
    const bool own = !Documents::at(written, row.at).is_null();
    row.name->setEnabled(own);
    row.reset->setVisible(own);
  }
}

QFormLayout* Inspector::section(const QString& title) {
  auto* head = new QLabel(title);
  head->setObjectName("section");
  column_->addWidget(head);
  auto* form = new QFormLayout;
  form->setContentsMargins(12, 2, 8, 8), form->setSpacing(6);
  form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
  form->setLabelAlignment(Qt::AlignLeft);
  column_->addLayout(form);
  return form;
}

void Inspector::build(const Json& node) {
  rows_.clear();
  const int scrolled = verticalScrollBar() != nullptr ? verticalScrollBar()->value() : 0;
  auto* page = new QWidget;
  column_ = new QVBoxLayout(page);
  column_->setContentsMargins(0, 0, 0, 8), column_->setSpacing(0);

  // 무엇인가
  auto* title = new QLabel(at_.empty() ? QFileInfo(qt(path_)).completeBaseName() : qt(at_.back()));
  title->setObjectName("title");
  title->setTextFormat(Qt::PlainText);
  column_->addWidget(title);
  if (!note_.isEmpty()) {
    auto* note = new QLabel(note_);
    note->setWordWrap(true), note->setObjectName("note");
    column_->addWidget(note);
  }
  const Json from = Documents::seen(documents_.written(path_), at_)["extends"];
  if (from.is_string()) {
    auto* source = new QPushButton(qt(i18n::text("srf-simulator.editor.edit_source", QFileInfo(qt(from.as_string())).completeBaseName().toStdString())));
    connect(source, &QPushButton::clicked, this, [this] { emit source_wanted(at_); });
    auto* line = new QHBoxLayout;
    line->setContentsMargins(12, 0, 8, 6);
    line->addWidget(source), line->addStretch();
    column_->addLayout(line);
  }

  const auto& fields = fields_of(at_, whole_);
  std::set<std::string> done{"pose", "extends"};
  if (std::any_of(fields.begin(), fields.end(), [](const Field& field) { return std::string(field.name) == "pose"; }) && !at_.empty()) add_pose(), done.insert("scale");  // 자리 묶음에 있다

  add_seed(node), done.insert("seed");

  const auto usable = [&](const std::string& key) { return done.count(key) == 0 && !node[key].is_null() && !node[key].is_object() && !names_things(key); };
  const auto each = [&](const std::set<std::string>* wanted, const QString& name) {
    QFormLayout* form = nullptr;
    const auto put = [&](const std::string& key) {
      if ((wanted != nullptr && wanted->count(key) == 0) || !node.contains(key) || !usable(key)) return;
      if (form == nullptr) form = section(name);
      Keys at = at_;
      at.push_back(key);
      add_row(form, at, node[key]);
      done.insert(key);
    };
    for (const auto& field : fields) put(field.name);
    for (const auto& [key, _] : node.as_object()) put(key);
  };
  const auto map = [&](const std::string& key, const Json& value) {  // 맵인 칸 (관절 · 조명 · 길 …) 은 제 묶음으로
    if (!value.is_object() || key == "pose" || names_things(key) || !done.insert(key).second) return;
    Keys at = at_;
    at.push_back(key);
    add_rows(section(*label_of(key) != '\0' ? QString(i18n::tr(label_of(key))) : qt(key)), value, at);
  };
  map("joint", node["joint"]);  // 어떻게 붙었나가 먼저다
  for (const auto& [name, keys] : groups()) each(&keys, i18n::tr(name));
  each(nullptr, i18n::tr("srf-simulator.editor.group_rest"));
  for (const auto& [key, value] : node.as_object()) map(key, value);

  add_ = new QToolButton;
  add_->setText(i18n::tr("srf-simulator.editor.add_field"));
  add_->setPopupMode(QToolButton::InstantPopup);
  add_->setMenu(new QMenu(add_));
  connect(add_->menu(), &QMenu::aboutToShow, this, &Inspector::fill_add_menu);
  auto* line = new QHBoxLayout;
  line->setContentsMargins(12, 10, 8, 0);
  line->addWidget(add_), line->addStretch();
  column_->addLayout(line);
  column_->addStretch();
  if (auto* old = takeWidget()) old->deleteLater();  // 지금 부른 칸이 그 안에 있을 수 있다
  setWidget(page);
  verticalScrollBar()->setValue(scrolled);
}

void Inspector::add_rows(QFormLayout* form, const Json& map, const Keys& at) {
  for (const auto& [key, value] : map.as_object()) {
    if (value.is_null() || key == "keyframes") continue;  // 키는 화면 아래 타임라인에서
    Keys here = at;
    here.push_back(key);
    if (value.is_object()) add_rows(form, value, here);
    else add_row(form, here, value);
  }
}

// 자리: 적혀 있지 않아도 늘 보인다
void Inspector::add_pose() {
  QFormLayout* form = section(i18n::tr("srf-simulator.field.pose"));
  Keys pose = at_;
  pose.push_back("pose");
  const bool part = at_.size() > 1 && at_[at_.size() - 2] == "parts";  // 부품에는 roll 이 없다
  const bool floor = stands_on_floor(documents_.shown(path_, at_));
  const auto triple = [&](const char* label, const std::array<const char*, 3>& names, double unit) {
    auto* line = new QHBoxLayout;
    line->setSpacing(2);
    for (std::size_t i = 0; i < 3; ++i) {
      const std::string name = names[i];
      if ((part && name == "roll") || (floor && (name == "z" || name == "roll" || name == "pitch"))) continue;
      Keys at = pose;
      at.push_back(names[i]);
      auto* number = new Number([this, at, unit](double value) { set(at, Json(std::round(value * unit * 1e6) / 1e6)); });
      line->addWidget(new Scrub(QString("XYZ").mid(static_cast<int>(i), 1), kAxis[i], number));
      line->addWidget(number, 1);
      auto* reset = new QToolButton;  // 줄마다 하나면 된다: 아래에서 pose 줄이 맡는다
      reset->hide();
      auto* quiet = new QLabel;
      quiet->hide(), quiet->setParent(form->parentWidget()), reset->setParent(form->parentWidget());
      rows_.push_back({at, [number, unit](const Json& value) { number->show_value(std::round(value.as_double() / unit * 1e4) / 1e4); }, quiet, reset});
    }
    form->addRow(new QLabel(label), line);
  };
  triple(i18n::tr("srf-simulator.editor.place_m"), {"x", "y", "z"}, 1.0);
  triple(i18n::tr("srf-simulator.editor.turn_degrees"), {"roll", "pitch", "yaw"}, M_PI / 180.0);
  if (floor) return;  // 로봇은 제 크기 그대로
  Keys at = at_;
  at.push_back("scale");
  add_row(form, at, Json(1.0));
}

void Inspector::add_seed(const Json& node) {
  const auto names = Documents::shapes_of(node);
  if (names.empty() || (at_.empty() ? is_world(documents_, path_) : at_[at_.size() - 2] != "objects")) return;  // 월드의 배치는 위의 탭에서
  QFormLayout* form = section(i18n::tr("srf-simulator.editor.group_seed"));
  Keys at = at_;
  at.push_back("seed");
  const auto put = [this, at](const QString& text) {  // 빈 칸 = 안 적는다
    change([&] {
      if (!text.isEmpty()) {
        const Seed seed = Seed::parse(text.toStdString());
        return documents_.set(path_, at, seed.number ? Json(static_cast<double>(*seed.number)) : Json("random"));
      }
      if (!Documents::at(documents_.written(path_), at).is_null()) documents_.forget(path_, at);
    });
  };
  auto* seed = new QLineEdit;
  seed->setPlaceholderText(i18n::tr("srf-simulator.editor.seed_follows"));
  connect(seed, &QLineEdit::editingFinished, this, [this, seed, put, at] {
    if (seed->text().trimmed() != qt(line_of(documents_.shown(path_, at))) && !(seed->text().trimmed().isEmpty() && documents_.shown(path_, at).is_null())) put(seed->text().trimmed());
  });
  auto* label = new QLabel("seed");
  label->setFixedWidth(92);
  auto* reset = new QToolButton;
  reset->setText("✕"), reset->setAutoRaise(true), reset->setToolTip(i18n::tr("srf-simulator.editor.reset"));
  connect(reset, &QToolButton::clicked, this, [put] { put({}); });
  auto* line = new QHBoxLayout;
  line->setSpacing(2);
  line->addWidget(seed, 1);
  line->addWidget(reset);
  form->addRow(label, line);
  auto* box = new QComboBox;
  box->setObjectName("shapes");
  box->setFocusPolicy(Qt::StrongFocus);
  box->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon), box->setMinimumContentsLength(6);
  box->addItem(i18n::tr("srf-simulator.editor.seed_auto"));
  box->addItem(i18n::tr("srf-simulator.editor.base_shape"));
  for (std::size_t i = 0; i < names.size(); ++i) box->addItem(QString("%1  ·  seed %2").arg(qt(names[i])).arg(i + 1));
  connect(box, &QComboBox::activated, this, [put](int index) { put(index == 0 ? QString() : QString::number(index - 1)); });
  auto* name = new QLabel(i18n::tr("srf-simulator.editor.group_shape"));
  name->setFixedWidth(92);
  form->addRow(name, box);
  auto* why = new QLabel;
  why->setWordWrap(true), why->setObjectName("note");
  form->addRow(why);
  const auto show = [this, seed, box, why, names, at](const Json& now) {
    if (!seed->hasFocus() || !seed->isModified()) seed->setText(now.is_null() ? QString() : qt(line_of(now)));
    const auto called = [&](std::uint32_t number) {
      const std::size_t i = number % (1 + names.size());
      return i == 0 ? std::string(i18n::tr("srf-simulator.editor.base_shape")) : names[i - 1];
    };
    if (now.is_number()) {
      const auto number = static_cast<std::uint32_t>(now.as_double());
      const QSignalBlocker quiet(box);
      box->setCurrentIndex(1 + static_cast<int>(number % (1 + names.size())));
      const bool here = !Documents::at(documents_.written(path_), at).is_null();
      return why->setText(qt(i18n::text(here ? "srf-simulator.editor.seed_here" : "srf-simulator.editor.seed_in_file", line_of(now), called(number))));
    }
    box->setCurrentIndex(0);
    if (now.is_string()) return why->setText(i18n::tr("srf-simulator.editor.seed_random"));
    if (whole_ == Whole::Object) return why->setText(i18n::tr("srf-simulator.editor.seed_where_placed"));
    const Json above = documents_.effective(path_)["seed"];
    if (above.is_string()) return why->setText(i18n::tr("srf-simulator.editor.seed_random"));
    if (above.is_null()) return why->setText(i18n::tr("srf-simulator.editor.seed_nowhere"));
    why->setText(qt(i18n::text("srf-simulator.editor.seed_from_world", line_of(above), called(seed_for(static_cast<std::uint32_t>(above.as_double()), at_.back())))));
  };
  rows_.push_back({at, show, label, reset});
}

void Inspector::add_row(QFormLayout* form, const Keys& at, const Json& value) {
  const std::string name = at.back();
  const Keys above(at.begin(), at.end() - 1);
  auto* label = new QLabel(*label_of(name) != '\0' ? QString(i18n::tr(label_of(name))) : qt(name));
  label->setToolTip(qt(name));
  label->setWordWrap(true);
  label->setFixedWidth(92);
  auto* line = new QHBoxLayout;
  line->setSpacing(2);
  Row row{at, {}, label, new QToolButton};
  // 관절의 각은 도로 보인다 (파일은 rad)
  double unit = 1.0;
  if (const auto joint = std::find(above.begin(), above.end(), "joint"); joint != above.end() && (name == "lower" || name == "upper" || name == "position")) {
    const bool slides = documents_.shown(path_, Keys(above.begin(), joint + 1))["type"].as_string() == "prismatic";
    if (!slides) unit = M_PI / 180.0;
    label->setText(label->text() + (slides ? " (m)" : " (°)"));
  }

  if (const auto choices = choices_of(name, above); !choices.empty()) {
    auto* box = new QComboBox;
    box->setFocusPolicy(Qt::StrongFocus);
    box->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon), box->setMinimumContentsLength(6);  // 긴 이름이 창을 밀지 않게
    for (const auto& choice : choices) {
      box->addItem(i18n::tr(choice_label(choice)), qt(choice));
    }
    connect(box, &QComboBox::activated, this, [this, box, at, name] {
      const std::string choice = box->currentData().toString().toStdString();
      if (name == "shape") change([&] { set_shape(choice); });
      else if (name == "type" && at.size() > 2 && at[at.size() - 2] == "joint") change([&] { set_joint(documents_, path_, Keys(at.begin(), at.end() - 2), joint_type(choice)); });
      else set(at, Json(choice));
    });
    row.show = [box](const Json& now) { box->setCurrentIndex(box->findData(qt(now.as_string()))); };
    line->addWidget(box, 1);
  } else if (value.is_bool()) {
    auto* box = new QCheckBox;
    connect(box, &QCheckBox::clicked, this, [this, at](bool on) { set(at, Json(on)); });
    row.show = [box](const Json& now) { box->setChecked(now.as_bool()); };
    line->addWidget(box), line->addStretch();
  } else if (is_color(name, value)) {
    auto* button = new QPushButton;
    button->setFixedHeight(22);
    const auto color_of = [](const Json& now) {
      const auto part = [&](std::size_t i) { return static_cast<float>(std::clamp(now.as_array()[i].as_double(), 0.0, 1.0)); };
      return QColor::fromRgbF(part(0), part(1), part(2));
    };
    connect(button, &QPushButton::clicked, this, [this, at, color_of] {
      const Json old = documents_.shown(path_, at);
      QColorDialog dialog(color_of(old), this);
      dialog.setOption(QColorDialog::NoButtons, false);
      const auto put = [this, at](const QColor& color) {  // 고르는 동안에도 화면이 따라 바뀐다
        Json out = Json::array();
        for (const float one : {color.redF(), color.greenF(), color.blueF()}) out.push(std::round(static_cast<double>(one) * 1000.0) / 1000.0);
        set(at, out);
      };
      connect(&dialog, &QColorDialog::currentColorChanged, this, put);
      if (dialog.exec() == QDialog::Accepted) put(dialog.selectedColor());
      else set(at, old);
    });
    row.show = [button, color_of](const Json& now) {
      if (now.as_array().size() == 3) button->setStyleSheet(QString("background: %1; border: 1px solid #555; border-radius: 3px;").arg(color_of(now).name()));
    };
    line->addWidget(button, 1);
  } else if (value.is_number() || numbers(value)) {
    const std::size_t count = value.is_number() ? 1 : value.as_array().size();
    std::vector<Number*> boxes;
    for (std::size_t i = 0; i < count; ++i) {
      auto* number = new Number([this, at, i, count, unit](double now) {
        if (!documents_.shown(path_, at).is_array()) return set(at, Json(unit == 1.0 ? now : std::round(now * unit * 1e6) / 1e6));  // 안 적은 scale 도
        Json list = Json::array();
        const Json old = documents_.shown(path_, at);
        for (std::size_t k = 0; k < old.as_array().size(); ++k) list.push(k == i ? Json(now) : old.as_array()[k]);
        set(at, list);
      });
      line->addWidget(new Scrub(count == 1 ? QString("↔") : QString("XYZ").mid(static_cast<int>(i), 1), count == 1 ? QColor(150, 155, 165) : kAxis[i], number));
      line->addWidget(number, 1);
      boxes.push_back(number);
    }
    if (name == "scale") {
      const QSignalBlocker quiet(boxes[0]);  // 0 이던 칸이 0.001 이 되는 것은 사람이 고친 것이 아니다
      boxes[0]->setMinimum(0.001);
    }
    row.show = [boxes, unit](const Json& now) {
      if (unit != 1.0) return boxes[0]->show_value(std::round(now.as_double() / unit * 1e3) / 1e3);
      if (now.is_null()) return boxes[0]->show_value(1.0);  // 안 적은 scale
      for (std::size_t i = 0; i < boxes.size(); ++i) boxes[i]->show_value(now.is_number() ? now.as_double() : i < now.as_array().size() ? now.as_array()[i].as_double() : 0.0);
    };
  } else if (takes_file(name)) {
    auto* button = new QPushButton;
    button->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);  // 긴 파일 이름이 창을 밀지 않게
    connect(button, &QPushButton::clicked, this, [this, at, name] {
      if (const std::string file = pick_file(name, documents_.shown(path_, at).as_string()); !file.empty()) set(at, Json(file));
    });
    row.show = [button](const Json& now) { button->setText(QFileInfo(qt(now.as_string())).fileName() + " …"), button->setToolTip(qt(now.as_string())); };
    line->addWidget(button, 1);
  } else {
    auto* text = new QLineEdit;
    connect(text, &QLineEdit::editingFinished, this, [this, text, at] {
      const Json old = documents_.shown(path_, at);
      if (text->text() == qt(line_of(old))) return;
      change([&] {
        const Json now = yaml::parse("v: " + text->text().toStdString())["v"];
        documents_.set(path_, at, old.is_string() && !now.is_number() ? Json(text->text().toStdString()) : now);
      });
    });
    row.show = [text](const Json& now) { if (!text->hasFocus() || !text->isModified()) text->setText(qt(line_of(now))); };
    line->addWidget(text, 1);
  }
  row.reset->setText("✕");
  row.reset->setAutoRaise(true);
  row.reset->setToolTip(i18n::tr("srf-simulator.editor.reset"));
  QSizePolicy keep = row.reset->sizePolicy();
  keep.setRetainSizeWhenHidden(true);
  row.reset->setSizePolicy(keep);
  connect(row.reset, &QToolButton::clicked, this, [this, at] {
    // 물려받은 것이 있으면 그 값으로 (적은 것만 지운다), 없으면 칸이 없어진다
    change([&] { documents_.forget(path_, at); });
  });
  line->addWidget(row.reset);
  form->addRow(label, line);
  rows_.push_back(std::move(row));
}

void Inspector::change(const std::function<void()>& what) {
  try {
    what();
  } catch (const std::exception& error) {
    emit failed(qt(i18n::local_message(error)));
    QTimer::singleShot(0, this, &Inspector::refresh);
  }
}

void Inspector::set(const Keys& at, const Json& value) {
  if (documents_.shown(path_, at).dump() == value.dump()) return;
  std::string tag = "set";
  for (const auto& key : at) tag += "/" + key;
  change([&] { documents_.set(path_, at, value, tag); });
}

std::string Inspector::pick_file(const std::string& field, const std::string& now) {
  namespace fs = std::filesystem;
  const fs::path data = documents_.paths().packages.at("srf_simulator");
  std::string start = (field == "texture" ? data / "textures" : field == "mesh" ? data / "objects" / "meshes" : data / "robots").string();
  if (!now.empty()) {
    const auto old = yaml::resolve_path(now, path_, documents_.paths());
    if (fs::exists(old)) start = old;
  }
  const QString filter = field == "texture" ? "*.png *.jpg *.jpeg" : field == "mesh" ? "*.obj *.stl" : "*.urdf";
  const QString file = QFileDialog::getOpenFileName(this, i18n::tr(label_of(field)), qt(start), filter);
  return file.isEmpty() ? std::string() : srf_engine::portable_path(file.toStdString(), path_, documents_.paths());
}

void Inspector::set_shape(const std::string& shape) {
  const Json now = documents_.shown(path_, at_);
  // 지금 크기에서 새 모양의 크기를 어림한다
  const auto& size = now["size"].as_array();
  const double wide = size.size() == 3 ? std::min(size[0].as_double(), size[1].as_double()) / 2.0 : now["radius"].as_double(0.05);
  const double tall = size.size() == 3 ? size[2].as_double() : now["height"].as_double(2.0 * wide);
  std::vector<std::pair<std::string, Json>> needs{{"shape", Json(shape)}};
  if (shape == "box") {
    Json box = Json::array();
    for (const double one : {2.0 * wide, 2.0 * wide, tall}) box.push(one);
    needs.emplace_back("size", box);
  } else if (shape == "mesh") {
    const std::string file = pick_file("mesh", now["mesh"].as_string());
    if (file.empty()) return refresh();
    needs.emplace_back("mesh", Json(file));
  } else {
    needs.emplace_back("radius", Json(wide));
    if (shape != "sphere") needs.emplace_back("height", Json(shape == "capsule" ? std::max(tall, 2.0 * wide) : tall));
  }
  std::string tag = "shape " + shape;  // 되돌리기는 한 번에
  for (const auto& key : at_) tag += "/" + key;
  const auto in = [this](const std::string& key) {
    Keys out = at_;
    out.push_back(key);
    return out;
  };
  for (const char* key : {"size", "radius", "height", "mesh", "scale", "collides"})
    if (now.contains(key) && !now[key].is_null() && (std::string(key) != "collides" || shape == "mesh")) documents_.remove(path_, in(key), tag);
  for (const auto& [key, value] : needs) documents_.set(path_, in(key), value, tag);
}

void Inspector::fill_add_menu() {
  QMenu* menu = add_->menu();
  menu->clear();
  const auto put = [&](QMenu* to, const Keys& at) {
    const Json now = documents_.shown(path_, at);
    for (const Field& field : fields_of(at, whole_)) {
      if ((now.contains(field.name) && !now[field.name].is_null()) || names_things(field.name) || std::string(field.name) == "pose" || std::string(field.name) == "seed") continue;  // seed 는 제 묶음이 있다
      if (std::string(field.name) == "scale" && !at_.empty()) continue;  // 늘 보이는 칸
      to->addAction(i18n::tr(field.label), this, [this, at, field] {
        Keys here = at;
        here.push_back(field.name);
        Json value = yaml::parse(std::string("v: ") + field.usual)["v"];
        if (takes_file(field.name)) {
          const std::string file = pick_file(field.name, {});
          if (file.empty()) return;
          value = Json(file);
        }
        if (std::string(field.name) == "animation") {
          const std::string joint = documents_.shown(path_, at)["joint"]["type"].as_string();
          return change([&] { set_animation(documents_, path_, at, joint == "continuous" ? Motion::Spin : joint.empty() || joint == "fixed" ? Motion::Lift : Motion::Swing); });
        }
        if (std::string(field.name) == "joint") return change([&] { set_joint(documents_, path_, at, JointType::Fixed); });
        change([&] { documents_.set(path_, here, value); });
      });
    }
  };
  put(menu, at_);
  const Json here = documents_.shown(path_, at_);
  for (const auto& [key, value] : here.as_object()) {  // 관절 · 조명 … 안의 칸
    if (!value.is_object() || key == "pose" || names_things(key)) continue;
    Keys at = at_;
    at.push_back(key);
    auto* sub = new QMenu(i18n::tr(label_of(key)), menu);
    put(sub, at);
    if (!sub->isEmpty()) menu->addMenu(sub);
  }
  if (menu->isEmpty()) menu->addAction(i18n::tr("srf-simulator.editor.nothing_to_add"))->setEnabled(false);
}

}  // namespace srf_simulator::editor
