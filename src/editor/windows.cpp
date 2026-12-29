#include "windows.hpp"

#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QCloseEvent>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDockWidget>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QTabBar>
#include <QSpinBox>
#include <QInputDialog>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRandomGenerator>
#include <QSettings>
#include <QStandardPaths>
#include <QStatusBar>
#include <QStyle>
#include <QStyleFactory>
#include <QTabWidget>
#include <QTableWidget>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <limits>

#include "inspector.hpp"
#include "library.hpp"
#include "outline.hpp"
#include "timeline.hpp"
#include "connect.hpp"
#include "srf_engine/util/i18n/in_language.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/robots/urdf_convert.hpp"
#ifdef SRF_SIMULATOR_USD
#include "srf_simulator/usd/usd_export.hpp"
#include "srf_simulator/usd/usd_import.hpp"
#endif

namespace srf_simulator::editor {

namespace fs = std::filesystem;
namespace i18n = srf_engine::i18n;
using srf_engine::Json;

namespace {
QString tr_text(const char* key) { return QString::fromUtf8(i18n::tr(key)); }
QString qt(const std::string& text) { return QString::fromStdString(text); }
QString stem(const std::string& path) { return qt(fs::path(path).stem().string()); }
void say_error(QWidget* parent, const std::exception& error) { QMessageBox::warning(parent, qApp->applicationDisplayName(), qt(i18n::local_message(error))); }

std::string base_of(const std::string& name) {  // desk_3 → desk
  const auto at = name.find_last_not_of("0123456789");
  return at != std::string::npos && at + 1 < name.size() && name[at] == '_' ? name.substr(0, at) : name;
}
}  // namespace

void dress(QApplication& application) {
  application.setStyle(QStyleFactory::create("Fusion"));
  QPalette colors;
  const QColor back(43, 45, 49), field(30, 31, 34), text(222, 224, 228), faint(128, 132, 140), accent(53, 116, 240);
  for (const auto role : {QPalette::Window, QPalette::Button, QPalette::AlternateBase}) colors.setColor(role, back);
  colors.setColor(QPalette::Base, field), colors.setColor(QPalette::ToolTipBase, field);
  for (const auto role : {QPalette::WindowText, QPalette::Text, QPalette::ButtonText, QPalette::ToolTipText, QPalette::BrightText}) colors.setColor(role, text);
  colors.setColor(QPalette::PlaceholderText, faint);
  for (const auto role : {QPalette::WindowText, QPalette::Text, QPalette::ButtonText}) colors.setColor(QPalette::Disabled, role, faint);
  colors.setColor(QPalette::Highlight, accent), colors.setColor(QPalette::HighlightedText, Qt::white), colors.setColor(QPalette::Link, accent);
  application.setPalette(colors);
  application.setStyleSheet(R"(
    QMainWindow::separator { background: #1e1f22; width: 4px; height: 4px; }
    QMenuBar { background: #2b2d31; padding: 2px; } QMenuBar::item { padding: 4px 10px; border-radius: 4px; } QMenuBar::item:selected { background: #3d4047; }
    QMenu { background: #2b2d31; border: 1px solid #45484f; padding: 4px; } QMenu::item { padding: 5px 26px 5px 14px; border-radius: 4px; } QMenu::item:selected { background: #3574f0; }
    QMenu::item:disabled { color: #80848c; } QMenu::separator { height: 1px; background: #45484f; margin: 4px 8px; }
    QToolBar { background: #2b2d31; border: none; border-bottom: 1px solid #1e1f22; padding: 4px 6px; spacing: 3px; } QToolBar::separator { background: #45484f; width: 1px; margin: 5px 6px; }
    QToolButton { font-size: 13px; padding: 5px 9px; border: 1px solid transparent; border-radius: 5px; } QToolButton:hover { background: #3d4047; } QToolButton:checked { background: #2e436e; border-color: #3574f0; } QToolButton:disabled { color: #6a6e76; }
    QToolButton#play { background: #2b7a4b; color: white; font-weight: bold; padding: 5px 14px; } QToolButton#play:hover { background: #33915a; } QToolButton#play[on="true"] { background: #a63a34; } QToolButton#play[on="true"]:hover { background: #bf443d; }
    QLabel#clock { color: #a0a4ac; padding-left: 8px; }
    QToolButton::menu-indicator { image: none; }
    QPushButton { background: #3d4047; border: 1px solid #4e5157; border-radius: 5px; padding: 4px 12px; } QPushButton:hover { background: #484c54; } QPushButton:default { background: #3574f0; border-color: #3574f0; }
    QLineEdit, QDoubleSpinBox, QComboBox { background: #1e1f22; border: 1px solid #45484f; border-radius: 4px; padding: 3px 6px; selection-background-color: #3574f0; } QDoubleSpinBox { padding: 3px 2px; }
    QLineEdit:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #3574f0; }
    QTreeWidget, QListWidget, QPlainTextEdit, QTableWidget { background: #1e1f22; border: 1px solid #393b40; border-radius: 5px; outline: none; }
    QTreeWidget::item { padding: 3px 2px; } QTreeWidget::item:hover, QListWidget::item:hover { background: #2f3238; } QTreeWidget::item:selected, QListWidget::item:selected { background: #2e436e; color: white; }
    QListWidget#groups::item { padding: 6px 8px; border-radius: 4px; }
    QDockWidget { font-weight: bold; } QDockWidget::title { background: #2b2d31; padding: 7px 10px; }
    QTabWidget::pane { border: none; } QTabBar::tab { padding: 7px 16px; color: #a0a4ac; border-bottom: 2px solid transparent; } QTabBar::tab:selected { color: white; border-bottom-color: #3574f0; }
    QLabel#note { color: #8f96a3; font-size: 11px; padding: 0px 12px 6px 12px; } QTabBar#shapes::tab { padding: 5px 12px; }
    QLabel#title { font-size: 16px; font-weight: bold; padding: 10px 12px 8px 12px; }
    QLabel#section { background: #35373c; font-weight: bold; padding: 6px 12px; margin-top: 6px; }
    QLabel#problem { background: #8c2f2a; color: white; padding: 8px 12px; }
    QStatusBar { background: #2b2d31; color: #a0a4ac; border-top: 1px solid #1e1f22; }
    QScrollBar:vertical { width: 10px; background: transparent; } QScrollBar::handle:vertical { background: #4e5157; border-radius: 4px; min-height: 28px; margin: 1px; } QScrollBar::add-line, QScrollBar::sub-line { height: 0; width: 0; }
  )");
}

std::string save_as_with_question(QWidget* parent, Documents& documents, const std::string& path) {
  QSettings settings;
  const QString folder = documents.on_disk(path) && !documents.built_in(path)
                             ? QFileInfo(qt(path)).absolutePath()
                             : settings.value("save_folder", QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString();
  const QString file = QFileDialog::getSaveFileName(parent, tr_text("srf-simulator.editor.save_as"), QDir(folder).filePath(stem(path) + ".yaml"), "YAML (*.yaml)");
  if (file.isEmpty()) return {};
  settings.setValue("save_folder", QFileInfo(file).absolutePath());
  try {
    const std::string saved = documents.save_as(path, file.toStdString());
    if (auto* window = qobject_cast<QMainWindow*>(parent)) window->statusBar()->showMessage(qt(i18n::text("srf-simulator.editor.saved_in", saved)), 15000);
    return saved;
  } catch (const std::exception& error) {
    say_error(parent, error);
    return {};
  }
}

std::string save_with_question(QWidget* parent, Documents& documents, const std::string& path) {
  const bool only_as = documents.built_in(path) || !documents.on_disk(path);
  if (!documents.on_disk(path)) return save_as_with_question(parent, documents, path);
  QMessageBox box(QMessageBox::Question, tr_text("srf-simulator.editor.save"), stem(path) + ".yaml", QMessageBox::NoButton, parent);
  box.setInformativeText(only_as ? tr_text("srf-simulator.editor.built_in_only_as") : tr_text("srf-simulator.editor.how_to_save"));
  const auto* over = only_as ? nullptr : box.addButton(tr_text("srf-simulator.editor.overwrite"), QMessageBox::AcceptRole);
  const auto* as = box.addButton(tr_text("srf-simulator.editor.save_as"), only_as ? QMessageBox::AcceptRole : QMessageBox::ActionRole);
  box.addButton(tr_text("srf-simulator.editor.cancel"), QMessageBox::RejectRole);
  box.exec();
  if (box.clickedButton() == as) return save_as_with_question(parent, documents, path);
  if (over == nullptr || box.clickedButton() != over) return {};
  try {
    documents.save(path);
    return path;
  } catch (const std::exception& error) {
    say_error(parent, error);
    return {};
  }
}

// ---- 두 창이 같은 것 ----

DocumentWindow::DocumentWindow(Documents& documents, srf_engine::Node& node, Whole whole) : documents_(documents), node_(node), whole_(whole) {
  menuBar()->setNativeMenuBar(false);  // 어느 컴퓨터에서나 창 위쪽에
  file_ = menuBar()->addMenu(tr_text("srf-simulator.editor.menu"));
  edit_ = menuBar()->addMenu(tr_text("srf-simulator.editor.edit"));
  view_ = menuBar()->addMenu(tr_text("srf-simulator.editor.view"));
  bar_ = addToolBar(QString());
  bar_->setMovable(false);
  bar_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  bar_->setIconSize({16, 16});
  bar_->toggleViewAction()->setVisible(false);
  setContextMenuPolicy(Qt::NoContextMenu);

  stage_ = new Stage(documents_, node_, whole_ == Whole::World ? Stage::Kind::World : Stage::Kind::Object);
  problem_ = new QLabel;
  problem_->setObjectName("problem");
  problem_->setWordWrap(true);
  problem_->setTextFormat(Qt::PlainText);
  problem_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  problem_->hide();
  auto* middle = new QWidget;
  auto* column = new QVBoxLayout(middle);
  column->setContentsMargins(0, 0, 0, 0), column->setSpacing(0);
  timeline_ = new Timeline(documents_);
  column->addWidget(stage_, 1), column->addWidget(timeline_), column->addWidget(problem_);
  setCentralWidget(middle);

  const auto dock = [this](const QString& name, QWidget* inside, Qt::DockWidgetArea area) {
    auto* out = new QDockWidget(name);
    out->setObjectName(name);
    out->setFeatures(QDockWidget::NoDockWidgetFeatures);
    out->setWidget(inside);
    addDockWidget(area, out);
    return out;
  };
  setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);
  outline_ = new Outline(documents_, whole_);
  outline_->setMinimumWidth(180);  // 글이 긴 언어에서도 목록이 찌그러지지 않게
  inspector_ = new Inspector(documents_, whole_);
  text_ = new QPlainTextEdit;
  text_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  text_->setLineWrapMode(QPlainTextEdit::NoWrap);
  auto* tabs = new QTabWidget;
  tabs->setDocumentMode(true);
  tabs->addTab(inspector_, tr_text("srf-simulator.editor.fields"));
  tabs->addTab(text_, "YAML");
  auto* left = dock(tr_text(whole_ == Whole::World ? "srf-simulator.editor.in_the_world" : "srf-simulator.editor.in_the_object"), outline_, Qt::LeftDockWidgetArea);
  auto* right = dock(tr_text("srf-simulator.editor.fields"), tabs, Qt::RightDockWidgetArea);
  right->setTitleBarWidget(new QWidget);  // 탭이 이름이다
  resizeDocks({left, right}, {230, 340}, Qt::Horizontal);

  // 고르기 · 고치기: 메뉴와 단축키는 여기 한 벌
  const auto act = [this](QMenu* menu, const char* name, const QKeySequence& key, const std::function<void()>& run) {
    auto* out = menu->addAction(tr_text(name));
    out->setShortcut(key);
    connect(out, &QAction::triggered, this, run);
    return out;
  };
  auto* undo = act(edit_, "srf-simulator.editor.undo", QKeySequence::Undo, [this] { documents_.undo(path_); });
  auto* redo = act(edit_, "srf-simulator.editor.redo", QKeySequence::Redo, [this] { documents_.redo(path_); });
  edit_->addSeparator();
  auto* copy = act(edit_, "srf-simulator.editor.duplicate", QKeySequence("Ctrl+D"), [this] { duplicate(chosen_); });
  act(edit_, "srf-simulator.editor.rename", QKeySequence("F2"), [this] { outline_->rename(chosen_); });
  auto* drop = act(edit_, "srf-simulator.editor.remove", QKeySequence::Delete, [this] { if (chosen_.size() != 2 || chosen_[0] != "one_of") remove(chosen_); });  // 모양 · 배치 통째로는 탭의 메뉴에서
  drop->setShortcuts({QKeySequence(Qt::Key_Delete), QKeySequence(Qt::Key_Backspace)});  // 맥의 지우기 키는 Backspace 다
  auto* one = act(view_, "srf-simulator.editor.see_chosen", QKeySequence("F"), [this] { stage_->look_at(chosen_); });
  auto* all = act(view_, "srf-simulator.editor.see_all", QKeySequence("Shift+F"), [this] { stage_->look_at({}); });
  view_->addSeparator();
  auto* snap = view_->addAction(tr_text("srf-simulator.editor.snap"));
  snap->setCheckable(true);
  snap->setToolTip(tr_text("srf-simulator.editor.about_snap"));
  connect(snap, &QAction::toggled, stage_, &Stage::set_snap);
  auto* grid = view_->addAction(tr_text("srf-simulator.editor.grid"));
  grid->setCheckable(true);
  connect(grid, &QAction::toggled, stage_, &Stage::set_grid);
  auto* shells = view_->addAction(tr_text("srf-simulator.editor.show_collision"));
  shells->setCheckable(true), shells->setShortcut(QKeySequence("C"));
  shells->setToolTip(tr_text("srf-simulator.editor.about_collision") + "  (C)");
  connect(shells, &QAction::toggled, stage_, &Stage::set_collision);
  view_->addSeparator();
  struct Side {
    const char *name, *key;
    double yaw, pitch;
  };
  for (const Side& side : {Side{i18n::tr_later("srf-simulator.editor.from_front"), "1", M_PI / 2, 0.0}, Side{i18n::tr_later("srf-simulator.editor.from_side"), "3", M_PI, 0.0},
                           Side{i18n::tr_later("srf-simulator.editor.from_top"), "7", M_PI / 2, 1.5}, Side{i18n::tr_later("srf-simulator.editor.from_corner"), "0", 0.9, 0.55}})
    act(view_, side.name, QKeySequence(side.key), [this, side] { stage_->look_from(side.yaw, side.pitch); });
  edit_->addSeparator();
  act(edit_, "srf-simulator.editor.move", QKeySequence("G"), [this] { stage_->begin('g'); });
  act(edit_, "srf-simulator.editor.turn", QKeySequence("R"), [this] { stage_->begin('r'); });
  act(edit_, "srf-simulator.editor.resize", QKeySequence("S"), [this] { stage_->begin('s'); });
  // 이름은 freedesktop 것: 리눅스는 테마, 맥 · 윈도우는 Qt 가 그 컴퓨터의 그림으로 바꾼다. 없으면 글만
  undo->setIcon(QIcon::fromTheme("edit-undo")), redo->setIcon(QIcon::fromTheme("edit-redo"));
  copy->setIcon(QIcon::fromTheme("edit-copy")), drop->setIcon(QIcon::fromTheme("edit-delete"));
  one->setIcon(QIcon::fromTheme("edit-find")), all->setIcon(QIcon::fromTheme("zoom-fit-best"));
  bar_->addActions({undo, redo});
  bar_->addSeparator();
  bar_->addActions({copy, drop});
  bar_->addSeparator();
  bar_->addActions({one, all, snap, shells});
  for (auto* action : {undo, redo, copy, drop, one, all}) {  // 흔한 그림은 그림만 (이름은 가리키면). 그림이 없는 컴퓨터에서는 글이 남는다
    if (auto* button = qobject_cast<QToolButton*>(bar_->widgetForAction(action)); button != nullptr && !action->icon().isNull()) button->setToolButtonStyle(Qt::ToolButtonIconOnly);
  }
  for (auto* action : {undo, redo, copy, drop, one, all}) action->setToolTip(QString("%1  (%2)").arg(action->text(), action->shortcut().toString(QKeySequence::NativeText)));

  connect(outline_, &Outline::selected, this, &DocumentWindow::choose);
  connect(stage_, &Stage::selected, this, &DocumentWindow::choose);
  connect(outline_, &Outline::renamed, this, [this](const Keys& at, const QString& name) { rename(at, name.toStdString()); });
  const auto activated = [this](const Keys& at) {
    const Json object = Documents::seen(documents_.written(path_), at);
    if (object["extends"].is_string()) edit_source(at);
    else if (whole_ == Whole::World && at.size() > 1 && at[at.size() - 2] == "objects" && (object.contains("shape") || object.contains("parts") || object.contains("objects"))) take_out(at);
    else stage_->look_at(at);
  };
  connect(outline_, &Outline::activated, this, activated);
  connect(outline_, &Outline::dropped, this, [this](const Keys& from, const Keys& into) { guarded([&] { choose(move_into(documents_, path_, from, into)); }); });
  connect(stage_, &Stage::origin_moved, this, [this](const Keys& at, double x, double y, double z) { guarded([&] { move_origin(documents_, path_, at, {x, y, z, 0.0, 0.0, 0.0}); }); });
  connect(stage_, &Stage::activated, this, activated);
  connect(stage_, &Stage::painted, this, [this](const QString& picture, const Keys& at) { paint(picture.toStdString(), at); });
  const auto menu_at = [this](const Keys& at, const QPoint& global) {
    if (stage_->playing()) return;
    choose(at);
    QMenu menu(this);
    node_menu(menu, at);
    menu.exec(global);
  };
  connect(outline_, &Outline::menu_wanted, this, menu_at);
  connect(stage_, &Stage::menu_wanted, this, menu_at);
  connect(stage_, &Stage::point_menu_wanted, this, [this](const Keys& at, int point, const QPoint& global) {
    Keys here = at;
    here.insert(here.end(), {"path", "points"});
    const Json points = documents_.shown(path_, here);
    const auto chosen = static_cast<std::size_t>(point);
    if (chosen >= points.as_array().size()) return;
    const auto write = [this, here, points, chosen](const std::optional<Json>& value) {
      Json next = Json::array();
      for (std::size_t i = 0; i < points.as_array().size(); ++i) {
        if (i != chosen) next.push(points.as_array()[i]);
        else if (value) next.push(*value);
      }
      guarded([&] { documents_.set(path_, here, next); });
    };
    const Json now = points.as_array()[chosen];
    QMenu menu(this);
    menu.addSection(QString::number(point + 1));
    for (const double wait : {0.0, 1.0, 3.0, 10.0}) {
      auto* action = menu.addAction(wait == 0.0 ? tr_text("srf-simulator.editor.passes") : qt(i18n::text("srf-simulator.editor.rests", static_cast<int>(wait))), this, [write, now, wait] {
        Json one = now;
        one["wait"] = wait;
        write(one);
      });
      action->setCheckable(true), action->setChecked(now["wait"].as_double() == wait);
    }
    const bool back = now["reverse"].as_bool();
    auto* reverse = menu.addAction(tr_text("srf-simulator.editor.backwards"), this, [write, now, back] {
      Json one = now;
      one["reverse"] = !back;
      write(one);
    });
    reverse->setCheckable(true), reverse->setChecked(back);
    menu.addSeparator();
    menu.addAction(tr_text("srf-simulator.editor.remove"), this, [write] { write(std::nullopt); });
    menu.exec(global);
  });
  connect(inspector_, &Inspector::source_wanted, this, &DocumentWindow::edit_source);
  const auto problem = [this](const QString& why) {
    problem_->setText(why);
    problem_->setVisible(!why.isEmpty());
  };
  connect(stage_, &Stage::failed, this, problem);
  connect(inspector_, &Inspector::failed, this, problem);
  connect(timeline_, &Timeline::failed, this, problem);
  connect(stage_, &Stage::stopped, timeline_, [this] { timeline_->setEnabled(true); });
  connect(timeline_, &Timeline::held, stage_, &Stage::hold);
  connect(timeline_, &Timeline::played, stage_, &Stage::animate);
  connect(timeline_, &Timeline::wanted, this, [this] { guarded([&] { if (const auto at = mover(chosen_)) set_animation(documents_, path_, *at, Motion::Blank); }); });
  connect(stage_, &Stage::keyed, timeline_, [this](const std::map<std::string, double>& values) { timeline_->record(values); });
  connect(stage_, &Stage::progressed, timeline_, &Timeline::progress);
  connect(stage_, &Stage::key_pressed, timeline_, &Timeline::press);

  // 글 탭: 치는 동안 0.4 초 쉬면 반영한다
  auto* typed = new QTimer(this);
  typed->setSingleShot(true), typed->setInterval(400);
  connect(text_, &QPlainTextEdit::textChanged, typed, qOverload<>(&QTimer::start));
  connect(typed, &QTimer::timeout, this, [this] { documents_.set_text(path_, text_->toPlainText().toStdString(), "typing"); });
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });
  connect(&documents_, &Documents::changed, this, [this, typed] {
    if (path_.empty()) return;
    show_title();
    if (const QString now = qt(documents_.text(path_)); now != text_->toPlainText()) {
      const QSignalBlocker quiet(text_);
      text_->setPlainText(now);
      typed->stop();
    }
    try {  // 고른 것이 없어졌으면 문서 자신을
      if (!chosen_.empty() && documents_.shown(path_, chosen_).is_null() && !documents_.inherited(path_, chosen_)) choose({});
    } catch (const std::exception&) {
    }
  });
  statusBar()->showMessage(tr_text("srf-simulator.editor.how_to_edit"));
}

void DocumentWindow::show_document(const std::string& path) {
  path_ = path;
  chosen_.clear();
  outline_->show_document(path);
  stage_->show_document(path);
  inspector_->show_node(path, {});
  show_timeline();
  {
    const QSignalBlocker quiet(text_);
    text_->setPlainText(qt(documents_.text(path)));
  }
  show_title();
}

void DocumentWindow::show_title() {
  setWindowTitle(QString("%1%2 — %3").arg(documents_.modified(path_) ? "● " : "", stem(path_), qApp->applicationDisplayName()));
}

namespace {
bool is_robot(const Keys& at) { return at.size() > 1 && at[at.size() - 2] == "robots"; }  // 월드의 로봇
}  // namespace

Keys DocumentWindow::shape_at(Keys object) const {
  if (const std::string name = Documents::shape_of(documents_.shown(path_, object), shape_); !name.empty()) object.insert(object.end(), {"one_of", name});
  return object;
}

Keys DocumentWindow::in_shape(const Keys& at) const {
  Keys out;
  if (whole_ == Whole::World) {
    out.assign(at.begin() + (!at.empty() && at[0] == "one_of" ? 2 : 0), at.end());
    if (!out.empty() && out[0] != "objects" && out[0] != "robots") return at;  // 중력은 모든 배치가 같다
    Keys layout = shape_at({});
    layout.insert(layout.end(), out.begin(), out.end());
    return layout;
  }
  for (std::size_t i = 0; i + 1 < at.size(); i += 2) {
    if (at[i] == "one_of") continue;
    out = shape_at(out);
    out.insert(out.end(), {at[i], at[i + 1]});
  }
  return out.empty() ? shape_at({}) : out;
}

void DocumentWindow::choose(const Keys& wanted) {
  Keys at = wanted;
  QString note;
  try {
    at = in_shape(wanted);
    if (!at.empty() && documents_.shown(path_, at).is_null() && !documents_.inherited(path_, at)) at = in_shape({});  // 이 모양에는 없다
    const bool here = std::find(at.begin(), at.end(), "one_of") != at.end();
    if (here) note = tr_text("srf-simulator.editor.about_shape");
  } catch (const std::exception&) {  // 읽히지 않는 글: 화면이 까닭을 말한다
  }
  chosen_ = at;
  show_timeline();
  outline_->select(at);
  stage_->select(at.size() == 2 && at[0] == "one_of" ? Keys{} : at);
  inspector_->show_node(path_, at, note);
}

// 고른 것의 움직임이 적히는 곳: 물건이거나, 지금 보는 모양 (one_of) 의 칸. 없음 = 움직임을 넣을 수 없다
std::optional<Keys> DocumentWindow::mover(const Keys& wanted) const {
  const bool all = whole_ == Whole::Object && (wanted.empty() || (wanted.size() == 2 && wanted[0] == "one_of"));  // 관절이 없어도 움직인다
  const Keys at = all ? Keys{} : wanted;
  if (!all && (at.size() < 2 || at[at.size() - 2] != "objects")) return std::nullopt;
  const Json object = documents_.shown(path_, at);
  const std::string joint = object["joint"]["type"].as_string();
  if (!object.is_object() || (all && !joint.empty())) return std::nullopt;  // 서랍처럼 다른 물건에 붙이는 것
  if ((joint.empty() || joint == "fixed" || joint == "floating") && ((whole_ != Whole::World && !all) || !object["urdf"].is_null() || !object["soft"].is_null())) return std::nullopt;
  return whole_ == Whole::Object ? shape_at(at) : at;
}

void DocumentWindow::show_timeline() {
  std::optional<Keys> at;
  try {
    at = mover(chosen_);
    if (at) if (const Json object = documents_.shown(path_, object_of(*at)); !object["path"].is_null() || !object["belt"].is_null()) return timeline_->show_node(path_, *at, false);  // 이미 다른 방법으로 움직인다
  } catch (const std::exception&) {  // 읽히지 않는 글
  }
  timeline_->show_node(path_, at.value_or(chosen_), at.has_value());
}

void DocumentWindow::exported(const std::string& file, const std::vector<std::string>& notes) {
  statusBar()->showMessage(qt(i18n::text("srf-simulator.editor.exported", file)), 15000);
  QStringList lines;
  for (const auto& note : notes) lines << "• " + qt(note);
  if (!lines.isEmpty()) QMessageBox::information(this, stem(file), lines.join("\n"));
}

void DocumentWindow::add_language() {
  auto* menu = menuBar()->addMenu(tr_text("srf-simulator.editor.language"));
  menu->setObjectName("language");
  for (const auto& code : i18n::languages()) {
    const QString name = [&] { const i18n::InLanguage in(code); return tr_text("srf-simulator.editor.language_name"); }();  // 그 언어로 적은 제 이름
    auto* action = menu->addAction(name, this, [this, code] { if (code != i18n::language()) emit language_wanted(qt(code)); }, Qt::QueuedConnection);  // 메뉴가 닫힌 뒤에
    action->setCheckable(true), action->setChecked(code == i18n::language());
  }
}

void DocumentWindow::add_export() {
  if (whole_ == Whole::Object) {  // URDF 는 물건 하나다
    file_->addAction(tr_text("srf-simulator.editor.export_urdf"), QKeySequence("Ctrl+Shift+E"), this, [this] {
      QSettings settings;
      const QString folder = QFileDialog::getExistingDirectory(this, tr_text("srf-simulator.editor.export_urdf"), settings.value("save_folder", QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString());
      if (folder.isEmpty()) return;
      settings.setValue("save_folder", folder);
      guarded([&] {
        ObjectConfig object = ObjectConfig::load(path_, documents_.paths(), documents_.texts());
        const auto done = robots::export_urdf(object, folder.toStdString());
        exported(done.file, done.notes);
      });
    });
  }
#ifdef SRF_SIMULATOR_USD
  file_->addAction(QIcon::fromTheme("document-export"), tr_text("srf-simulator.editor.export_usd"), QKeySequence("Ctrl+E"), this, [this] {
    QSettings settings;
    const QString folder = settings.value("save_folder", QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString();
    QString kind;
    QString file = QFileDialog::getSaveFileName(this, tr_text("srf-simulator.editor.export_usd"), QDir(folder).filePath(stem(path_) + ".usdz"), "USDZ (*.usdz);;USDA (*.usda);;USD (*.usd);;USDC (*.usdc)", &kind);
    if (file.isEmpty()) return;
    settings.setValue("save_folder", QFileInfo(file).absolutePath());
    if (!is_usd(file.toStdString())) file += kind.mid(kind.indexOf("(*") + 2).chopped(1);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    try {
      const WorldConfig config = whole_ == Whole::World ? WorldConfig::load(path_, documents_.paths(), documents_.texts()) : alone(path_, documents_.paths(), documents_.texts());
      const UsdExport done = export_usd(config, file.toStdString());
      QApplication::restoreOverrideCursor();
      exported(done.file, done.notes);
    } catch (const std::exception& error) {
      QApplication::restoreOverrideCursor();
      say_error(this, error);
    }
  });
#endif
}

void DocumentWindow::guarded(const std::function<void()>& what) {
  try {
    what();
  } catch (const std::exception& error) {
    problem_->setText(qt(i18n::local_message(error)));
    problem_->show();
  }
}

void DocumentWindow::node_menu(QMenu& menu, const Keys& at) {
  if (at.empty()) {
    menu.addAction(tr_text("srf-simulator.editor.see_all"), this, [this] { stage_->look_at({}); });
    return;
  }
  if (documents_.shown(path_, at).is_null()) {  // 이 모양에서 뺀 부품
    menu.addAction(tr_text("srf-simulator.editor.bring_back"), this, [this, at] { guarded([&] { documents_.forget(path_, at), choose(at); }); });
    return;
  }
  const bool in_a_shape = std::find(at.begin(), at.end(), "one_of") != at.end();
  if (Documents::seen(documents_.written(path_), at)["extends"].is_string()) {
    menu.addAction(tr_text("srf-simulator.editor.edit_file"), this, [this, at] { edit_source(at); });
    menu.addSeparator();
  }
  menu.addAction(tr_text("srf-simulator.editor.see_chosen"), this, [this, at] { stage_->look_at(at); });
  menu.addAction(tr_text("srf-simulator.editor.duplicate"), this, [this, at] { duplicate(at); });
  menu.addAction(tr_text("srf-simulator.editor.rename"), this, [this, at] { outline_->rename(at); });
  if (whole_ == Whole::World && !is_robot(at)) {  // 로봇은 앱이 몬다
    const bool has = !documents_.shown(path_, at)["path"]["points"].as_array().empty();
    auto* path = menu.addAction(tr_text("srf-simulator.editor.goes_along"), this, [this, at, has] {
      guarded([&] {
        set_path(documents_, path_, at, !has);
        choose(at);
        if (!has) statusBar()->showMessage(tr_text("srf-simulator.editor.about_path"), 15000);
      });
    });
    path->setCheckable(true), path->setChecked(has);
  }
  auto* animation = menu.addMenu(tr_text("srf-simulator.editor.motion"));
  animation_menu(*animation, at);
  if (animation->isEmpty()) menu.removeAction(animation->menuAction());
  if (in_a_shape && documents_.inherited(path_, at) && !Documents::at(documents_.written(path_), at).is_null())
    menu.addAction(tr_text("srf-simulator.editor.as_base"), this, [this, at] { guarded([&] { documents_.forget(path_, at), choose(at); }); });
  if (whole_ == Whole::Object && !in_a_shape) {
    menu.addSeparator();
    auto* joint = menu.addMenu(tr_text("srf-simulator.field.joint"));
    joint_menu(*joint, at);
    if (joint->isEmpty()) menu.removeAction(joint->menuAction());
    menu.addAction(tr_text("srf-simulator.editor.cover"), this, [this, at] {
      guarded([&] {
        const auto made = add_collision(documents_, path_, at);
        choose(made.front());
        statusBar()->showMessage(qt(i18n::text("srf-simulator.editor.covered", static_cast<int>(made.size()))), 8000);
      });
    });
  }
  menu.addSeparator();
  menu.addAction(tr_text("srf-simulator.editor.remove"), this, [this, at] { remove(at); });
}

void DocumentWindow::animation_menu(QMenu& menu, const Keys& wanted) {
  const auto on = mover(wanted);
  if (!on) return;
  const Keys at = *on;
  const Json object = documents_.shown(path_, object_of(at));
  const std::string joint = object["joint"]["type"].as_string();
  const bool jointed = !joint.empty() && joint != "fixed" && joint != "floating";
  const auto preset = [&](const char* name, Motion motion) { menu.addAction(tr_text(name), this, [this, at, motion] { guarded([&] { set_animation(documents_, path_, at, motion), choose(at); }); }); };
  preset("srf-simulator.editor.motion_blank", Motion::Blank);
  if (jointed) preset("srf-simulator.editor.motion_swing", Motion::Swing);
  else preset("srf-simulator.editor.motion_lift", Motion::Lift);
  if (joint == "continuous" || !jointed) preset("srf-simulator.editor.motion_spin", Motion::Spin);
  const Json now = documents_.shown(path_, at)["animation"];
  if (!now.is_object()) return;
  const auto options = [&](const char* key, const std::vector<std::pair<QString, Json>>& values, const Json& usual) {
    auto* sub = menu.addMenu(tr_text(label_of(key)));
    for (const auto& [text, value] : values) {
      auto* action = sub->addAction(text, this, [this, at, key = std::string(key), value = value] {
        Keys to = at;
        to.insert(to.end(), {"animation", key});
        guarded([&] { documents_.set(path_, to, value); });
      });
      action->setCheckable(true), action->setChecked((now[key].is_null() ? usual : now[key]).dump() == value.dump());
    }
  };
  menu.addSeparator();
  options("iteration_count", {{qt(i18n::text("srf-simulator.editor.times", 1)), Json(1.0)}, {qt(i18n::text("srf-simulator.editor.times", 3)), Json(3.0)}, {tr_text(choice_label("infinite")), Json("infinite")}}, Json(1.0));
  for (const auto& [key, usual] : {std::pair{"direction", "normal"}, {"timing_function", "ease"}, {"fill_mode", "none"}, {"play_state", "running"}}) {
    std::vector<std::pair<QString, Json>> values;
    for (const auto& choice : choices_of(key, {"animation"})) values.emplace_back(tr_text(choice_label(choice)), Json(choice));
    options(key, values, Json(usual));
  }
  menu.addSeparator();
  menu.addAction(tr_text("srf-simulator.editor.remove"), this, [this, at] {
    Keys to = at;
    to.push_back("animation");
    guarded([&] { documents_.remove(path_, to); });
  });
}

QToolButton* DocumentWindow::motion_button() {
  auto* out = new QToolButton;
  out->setText(tr_text("srf-simulator.editor.motion") + "  ▾");
  out->setToolTip(tr_text("srf-simulator.editor.about_motion"));
  out->setPopupMode(QToolButton::InstantPopup);
  auto* menu = new QMenu(out);
  out->setMenu(menu);
  connect(menu, &QMenu::aboutToShow, this, [this, menu] {
    menu->clear();
    animation_menu(*menu, chosen_);
    if (!menu->isEmpty()) return;
    const bool still = whole_ == Whole::Object && chosen_.size() > 1 && (chosen_[chosen_.size() - 2] == "parts" || chosen_[chosen_.size() - 2] == "objects");
    if (!still) return (void)menu->addAction(tr_text("srf-simulator.editor.choose_first"))->setEnabled(false);
    menu->addSection(tr_text("srf-simulator.editor.motion_of_all"));
    animation_menu(*menu, {});
    menu->addSeparator();
    menu->addSection(tr_text("srf-simulator.editor.joint_first"));
    joint_menu(*menu, chosen_);  // 그것만 움직이려면 관절이 있어야 한다: 여기서 바로
  });
  return out;
}

void DocumentWindow::joint_menu(QMenu& menu, const Keys& at) {
  if (at.size() < 2 || (at[at.size() - 2] != "objects" && at[at.size() - 2] != "parts")) return;
  const bool part = at[at.size() - 2] == "parts";
  const Json joint = documents_.shown(path_, at)["joint"];
  const std::string now = joint["type"].as_string();
  if (part) menu.addSection(tr_text("srf-simulator.editor.separate"));
  for (const char* type : {"revolute", "continuous", "prismatic", "fixed"}) {
    auto* action = menu.addAction(tr_text(choice_label(type)), this, [this, at, part, type] {
      guarded([&] {
        if (part) return choose(separate(documents_, path_, at, joint_type(type)));
        set_joint(documents_, path_, at, joint_type(type));
      });
    });
    if (!part) action->setCheckable(true), action->setChecked(now == type);
  }
  if (part) return;
  auto* loose = menu.addAction(tr_text("srf-simulator.editor.not_joined"), this, [this, at] { guarded([&] { set_joint(documents_, path_, at, std::nullopt); }); });
  loose->setCheckable(true), loose->setChecked(now.empty());
  if (now.empty() || now == "fixed") return;
  menu.addSection(tr_text("srf-simulator.field.axis"));
  const auto turn = [this, at](const std::array<double, 3>& axis) {
    Json value = Json::array();
    for (const double one : axis) value.push(one + 0.0);
    Keys to = at;
    to.insert(to.end(), {"joint", "axis"});
    guarded([&] { documents_.set(path_, to, value); });
  };
  std::array<double, 3> axis{1.0, 0.0, 0.0};
  if (joint["axis"].as_array().size() == 3) for (std::size_t i = 0; i < 3; ++i) axis[i] = joint["axis"].as_array()[i].as_double();
  for (std::size_t i = 0; i < 3; ++i) {
    std::array<double, 3> to{};
    to[i] = 1.0;
    auto* action = menu.addAction(QString("XYZ").mid(static_cast<int>(i), 1), this, [turn, to] { turn(to); });
    action->setCheckable(true), action->setChecked(axis == to);
  }
  menu.addAction(tr_text("srf-simulator.editor.other_way"), this, [turn, axis] { turn({-axis[0], -axis[1], -axis[2]}); });
}

void DocumentWindow::take_out(const Keys& at) {
  const bool beside = documents_.on_disk(path_) && !documents_.built_in(path_);
  const QString folder = beside ? QFileInfo(qt(path_)).dir().filePath("objects") : QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath("srf-simulator/objects");
  QMessageBox box(QMessageBox::Question, qt(at.back()), qt(i18n::text("srf-simulator.editor.take_out", at.back())), QMessageBox::NoButton, this);
  box.setInformativeText(qt(i18n::text("srf-simulator.editor.about_take_out", folder.toStdString())));
  const auto* make = box.addButton(tr_text("srf-simulator.editor.make_and_open"), QMessageBox::AcceptRole);
  box.addButton(tr_text("srf-simulator.editor.cancel"), QMessageBox::RejectRole);
  box.exec();
  if (box.clickedButton() != make) return;
  guarded([&] {
    const Keys base{"objects", at.back()};  // 다른 배치에서 눌러도 원본에 있는 것이면 원본에서
    (void)documents_.take_out(path_, Documents::at(documents_.written(path_), base).is_object() ? base : at, folder.toStdString());
    choose(at);
    edit_source(at);
  });
}

void DocumentWindow::edit_source(const Keys& at) {
  guarded([&] {
    const Json extends = Documents::seen(documents_.written(path_), at)["extends"];
    if (!extends.is_string()) throw i18n::Error("srf-simulator.editor.no_file_of_its_own", at.empty() ? "" : at.back().c_str());
    emit open_wanted(qt(srf_engine::yaml::resolve_path(extends.as_string(), path_, documents_.paths())));
  });
}

std::string DocumentWindow::free_name(const Keys& in, const std::string& base) const {
  Json now = documents_.shown(path_, in);
  if (whole_ == Whole::World && (in.back() == "objects" || in.back() == "robots")) {  // 월드의 이름은 물건과 로봇을 통틀어 하나씩이다
    Keys other = in;
    other.back() = in.back() == "objects" ? "robots" : "objects";
    const Json there = documents_.shown(path_, other);
    for (const auto& [name, one] : there.as_object()) now[name] = one;
  }
  int n = 1;
  while (now.contains(base + "_" + std::to_string(n))) ++n;
  return base + "_" + std::to_string(n);
}

void DocumentWindow::paint(const std::string& picture, Keys at) {
  guarded([&] {
    const Json now = documents_.shown(path_, at);
    if (!now.contains("shape")) {  // 모양이 하나뿐인 물건은 물건을 골라도 된다
      if (now["parts"].as_object().size() != 1) return statusBar()->showMessage(tr_text("srf-simulator.editor.texture_needs_a_shape"), 8000);
      at.insert(at.end(), {"parts", now["parts"].as_object().begin()->first});
    }
    Keys to = at;
    to.push_back("texture");
    documents_.set(path_, to, Json(srf_engine::portable_path(picture, path_, documents_.paths())));
    choose(at);
  });
}

void DocumentWindow::duplicate(const Keys& at) {
  if (at.empty()) return;
  guarded([&] {
    Keys in(at.begin(), at.end() - 1);
    if (is_robot(at)) in = {"robots"};  // 로봇은 모든 배치에 있다
    Json copy = Documents::seen(documents_.written(path_), at);
    if (!copy.is_object()) copy = Documents::at(documents_.effective(path_), at);  // 물려받은 것
    if (whole_ == Whole::Object && std::find(at.begin(), at.end(), "one_of") != at.end()) copy = documents_.shown(path_, at);  // 다른 칸만 적혀 있다
    if (!copy.is_object()) return;
    const Json place = documents_.shown(path_, at)["pose"];
    if (in.back() == "objects" || in.back() == "robots" || in.back() == "parts") {
      const bool world = whole_ == Whole::World;
      copy["pose"]["x"] = place["x"].as_double() + (world ? 0.3 : 0.05);  // 겹치지 않게 조금 옆에
    }
    const std::string name = free_name(in, base_of(at.back())), tag = "duplicate " + name;
    Keys to = in;
    to.push_back(name);
    documents_.set(path_, to, copy, tag);
    choose(to);
  });
}

void DocumentWindow::remove(const Keys& at) {
  if (at.empty()) return;
  guarded([&] {
    const std::string tag = "remove " + at.back();  // 되돌리기는 한 번에
    if (at.size() == 4 && is_robot(at)) throw i18n::Error("srf-simulator.editor.robots_are_everywhere", at.back().c_str());
    if (is_robot(at)) {  // 배치마다 적은 자리도 같이
      const Json layouts = documents_.written(path_)["one_of"];
      for (const auto& [layout, one] : layouts.as_object()) if (one["robots"].contains(at.back())) documents_.forget(path_, {"one_of", layout, "robots", at.back()}, tag);
    }
    documents_.remove(path_, at, tag);
  });
}

void DocumentWindow::rename(const Keys& at, const std::string& name) {
  guarded([&] {
    Keys to = at;
    to.back() = name;
    if (name.find('/') != std::string::npos || !documents_.shown(path_, to).is_null()) throw i18n::Error("srf-simulator.editor.name_is_taken", name.c_str());
    if (documents_.inherited(path_, at)) throw i18n::Error("srf-simulator.editor.name_is_inherited", at.back().c_str());
    const std::string tag = "rename " + at.back() + " " + name;
    if (whole_ == Whole::World && (at.front() == "objects" || at.front() == "robots") && !documents_.shown(path_, {at.front() == "objects" ? "robots" : "objects", name}).is_null()) throw i18n::Error("srf-simulator.editor.name_is_taken", name.c_str());
    if (is_robot(at)) {
      const Json layouts = documents_.written(path_)["one_of"];
      for (const auto& [layout, one] : layouts.as_object()) if (one["robots"].contains(at.back())) documents_.rename(path_, {"one_of", layout, "robots", at.back()}, name, tag);
    }
    documents_.rename(path_, at, name, tag);
    choose(to);
  });
  outline_->select(chosen_);
}

// ---- 물건 창 ----

QToolButton* DocumentWindow::dice(const std::function<void()>& roll) {
  auto* out = new QToolButton;
  out->setObjectName("dice");
  out->setText("🎲 " + tr_text("srf-simulator.editor.seed_again"));
  connect(out, &QToolButton::clicked, this, roll);
  return out;
}

// ---- 모양 (물건) · 배치 (월드) 의 탭 ----

void DocumentWindow::add_shapes(const std::function<void()>& add_seed) {
  const bool world = whole_ == Whole::World;
  addToolBarBreak();
  shapes_ = addToolBar(QString());
  shapes_->setMovable(false);
  shapes_->toggleViewAction()->setVisible(false);
  auto* name = new QLabel(tr_text(world ? "srf-simulator.editor.layouts" : "srf-simulator.editor.group_shape"));
  name->setContentsMargins(10, 0, 6, 0);
  shapes_->addWidget(name);
  tabs_ = new QTabBar;
  tabs_->setObjectName("shapes");
  tabs_->setExpanding(false), tabs_->setDrawBase(false), tabs_->setUsesScrollButtons(true);
  tabs_->setToolTip(tr_text("srf-simulator.editor.about_shapes"));
  tabs_->setContextMenuPolicy(Qt::CustomContextMenu);
  shapes_->addWidget(tabs_);
  auto* more = new QToolButton;
  more->setText("+"), more->setObjectName("add_shape");
  more->setToolTip(tr_text(world ? "srf-simulator.editor.add_layout" : "srf-simulator.editor.add_shape"));
  shapes_->addWidget(more);
  auto* spread = new QWidget;
  spread->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
  shapes_->addWidget(spread);
  add_seed();
  tried_ = new QLabel;
  tried_->setContentsMargins(8, 0, 12, 0), tried_->setMinimumWidth(110);
  shapes_->addWidget(tried_);

  connect(tabs_, &QTabBar::currentChanged, this, [this](int index) {
    if (index >= 0) go(static_cast<std::uint32_t>(index));
  });
  connect(more, &QToolButton::clicked, this, [this] { add_shape(Json::object()); });
  const auto rename_tab = [this](int index) {
    if (index < 1) return;
    const Keys at{"one_of", Documents::shapes_of(documents_.effective(path_))[static_cast<std::size_t>(index - 1)]};
    const QString now = QInputDialog::getText(this, tr_text("srf-simulator.editor.rename"), tr_text(whole_ == Whole::World ? "srf-simulator.editor.layouts" : "srf-simulator.editor.group_shape"), QLineEdit::Normal, qt(at.back())).trimmed();
    if (!now.isEmpty() && now != qt(at.back())) rename(at, now.toStdString());
  };
  connect(tabs_, &QTabBar::tabBarDoubleClicked, this, rename_tab);
  connect(tabs_, &QTabBar::customContextMenuRequested, this, [this, rename_tab](const QPoint& where) {
    const int index = tabs_->tabAt(where);
    if (index < 0) return;
    const std::string shape = index == 0 ? std::string() : Documents::shapes_of(documents_.effective(path_))[static_cast<std::size_t>(index - 1)];
    QMenu menu;
    menu.addAction(tr_text("srf-simulator.editor.duplicate"), this, [this, shape] { add_shape(shape.empty() ? Json::object() : documents_.effective(path_)["one_of"][shape]); });
    if (index > 0) {
      menu.addAction(tr_text("srf-simulator.editor.rename"), this, [rename_tab, index] { rename_tab(index); });
      menu.addAction(tr_text("srf-simulator.editor.remove"), this, [this, shape] { tabs_->setCurrentIndex(0), remove({"one_of", shape}); });
    }
    menu.exec(tabs_->mapToGlobal(where));
  });
}

void DocumentWindow::add_shape(const Json& value) {
  guarded([&] {
    const auto names = Documents::shapes_of(documents_.effective(path_));
    const std::string kind = whole_ == Whole::World ? "layout_" : "shape_";
    std::size_t n = names.size() + 2;  // shape_2 = seed 1: 원본이 첫째다
    while (!documents_.effective(path_)["one_of"][kind + std::to_string(n)].is_null()) ++n;
    documents_.set(path_, {"one_of", kind + std::to_string(n)}, value);
    show_shapes();  // 화면은 조금 뒤에 다시 읽는다: 탭은 지금
    tabs_->setCurrentIndex(static_cast<int>(names.size()) + 1);
  });
}

void DocumentWindow::show_shapes() {
  const Json& object = documents_.effective(path_);
  shapes_->setVisible(whole_ == Whole::World || !stands_on_floor(object));  // urdf 는 모양이 하나다
  const auto names = Documents::shapes_of(object);
  QStringList wanted{tr_text("srf-simulator.editor.base_shape")}, now;
  for (std::size_t i = 0; i < names.size(); ++i) wanted << QString("%1  ·  seed %2").arg(qt(names[i])).arg(i + 1);
  for (int i = 0; i < tabs_->count(); ++i) now << tabs_->tabText(i);
  if (now != wanted) {
    const QSignalBlocker quiet(tabs_);
    while (tabs_->count() > wanted.size()) tabs_->removeTab(tabs_->count() - 1);
    for (int i = 0; i < wanted.size(); ++i) i < tabs_->count() ? tabs_->setTabText(i, wanted[i]) : (void)tabs_->addTab(wanted[i]);
  }
  if (shape_ > names.size()) shape_ %= static_cast<std::uint32_t>(1 + names.size());  // 보던 것이 없어졌다
  const QSignalBlocker quiet(tabs_);
  tabs_->setCurrentIndex(static_cast<int>(shape_));
  tried_->setText("→  " + (shape_ == 0 ? tr_text("srf-simulator.editor.base_shape") : qt(names[shape_ - 1])));
}

ObjectWindow::ObjectWindow(Documents& documents, srf_engine::Node& node, const std::string& path) : DocumentWindow(documents, node, Whole::Object) {
  setAttribute(Qt::WA_DeleteOnClose);
  resize(1240, 780);
  auto* save = new QAction(tr_text("srf-simulator.editor.save"), this);
  save->setShortcut(QKeySequence::Save);
  save->setIcon(QIcon::fromTheme("document-save"));
  connect(save, &QAction::triggered, this, [this] { (void)save_with_question(this, documents_, path_); });
  file_->addAction(save);
  file_->addAction(tr_text("srf-simulator.editor.save_as"), QKeySequence::SaveAs, this, [this] { (void)save_as_with_question(this, documents_, path_); });
  add_export();
  file_->addSeparator();
  file_->addAction(tr_text("srf-simulator.editor.close"), QKeySequence::Close, this, [this] { close(); });
  bar_->insertAction(bar_->actions().front(), save);
  bar_->insertSeparator(bar_->actions().at(1));

  // 부품 더하기: 고른 것이 든 물건에
  bar_->addSeparator();
  auto* add = new QToolButton;
  add->setText("+ " + tr_text("srf-simulator.editor.a_part") + "  ▾");
  add->setPopupMode(QToolButton::InstantPopup);
  auto* parts = new QMenu(add);
  add->setMenu(parts);
  bar_->addWidget(add);
  struct Part {
    const char *kind, *label, *yaml;
  };
  using i18n::tr_later;
  for (const Part& part : {Part{"box", tr_later("srf-simulator.editor.part_box"), "{shape: box, size: [0.1, 0.1, 0.1]}"},
                           Part{"cylinder", tr_later("srf-simulator.editor.part_cylinder"), "{shape: cylinder, radius: 0.05, height: 0.1}"},
                           Part{"sphere", tr_later("srf-simulator.editor.part_sphere"), "{shape: sphere, radius: 0.05}"},
                           Part{"capsule", tr_later("srf-simulator.editor.part_capsule"), "{shape: capsule, radius: 0.03, height: 0.15}"},
                           Part{"mesh", tr_later("srf-simulator.editor.part_mesh"), "{shape: mesh}"}}) {
    parts->addAction(tr_text(part.label), this, [this, part] {
      guarded([&] {
        Json value = srf_engine::yaml::parse(std::string("v: ") + part.yaml)["v"];
        if (std::string(part.kind) == "mesh") {
          const QString file = QFileDialog::getOpenFileName(this, tr_text(part.label), qt((fs::path(documents_.paths().packages.at("srf_simulator")) / "objects" / "meshes").string()), "*.obj *.stl");
          if (file.isEmpty()) return;
          value["mesh"] = Json(srf_engine::portable_path(file.toStdString(), path_, documents_.paths()));
        }
        Keys in = shape_at(object_of(chosen_));
        in.push_back("parts");
        in.push_back(free_name(in, part.kind));
        documents_.set(path_, in, value);
        choose(in);
      });
    });
  }
  using i18n::tr_later;
  parts->addSeparator();
  auto* shells = parts->addMenu(tr_text("srf-simulator.editor.a_collision"));
  for (const Part& part : {Part{"box", tr_later("srf-simulator.editor.part_box"), "{shape: box, size: [0.1, 0.1, 0.1], visible: false}"},
                           Part{"cylinder", tr_later("srf-simulator.editor.part_cylinder"), "{shape: cylinder, radius: 0.05, height: 0.1, visible: false}"},
                           Part{"sphere", tr_later("srf-simulator.editor.part_sphere"), "{shape: sphere, radius: 0.05, visible: false}"},
                           Part{"capsule", tr_later("srf-simulator.editor.part_capsule"), "{shape: capsule, radius: 0.03, height: 0.15, visible: false}"}})
    shells->addAction(tr_text(part.label), this, [this, part] {
      guarded([&] {
        Keys in = shape_at(object_of(chosen_));
        in.push_back("parts");
        in.push_back(free_name(in, "solid"));
        documents_.set(path_, in, srf_engine::yaml::parse(std::string("v: ") + part.yaml)["v"]);
        choose(in);
      });
    });
  parts->addAction(tr_text("srf-simulator.editor.a_jointed_object"), this, [this] {
    guarded([&] {
      Keys at = shape_at(object_of(chosen_));
      at.push_back("objects");
      const std::string name = free_name(at, "link"), tag = "link " + name;
      at.push_back(name);
      documents_.set(path_, at, srf_engine::yaml::parse("v: {body_type: dynamic, mass: 0.3, contact_shadow: none, parts: {body: {shape: box, size: [0.2, 0.05, 0.05], color: [0.35, 0.6, 0.9], pose: {x: 0.1}}}, "
                                                        "joint: {type: revolute, axis: [0, 0, 1], limit: {lower: -1.5708, upper: 1.5708}}}")["v"], tag);
      choose(at);
    });
  });

  // 어떻게 이어졌나: 뼈 · 관절 · 움직여 보기
  auto* joint = new QToolButton;
  joint->setText(tr_text("srf-simulator.field.joint") + "  ▾");
  joint->setPopupMode(QToolButton::InstantPopup);
  auto* joints = new QMenu(joint);
  joint->setMenu(joints);
  connect(joints, &QMenu::aboutToShow, this, [this, joints] {
    joints->clear();
    joint_menu(*joints, chosen_);
    if (joints->isEmpty()) joints->addAction(tr_text("srf-simulator.editor.choose_first"))->setEnabled(false);
  });
  bar_->addWidget(joint);
  bar_->addWidget(motion_button());
  const auto toggle = [this](const char* name, const char* about, const char* key, const std::function<void(bool)>& run) {
    auto* out = view_->addAction(tr_text(name));
    out->setCheckable(true), out->setShortcut(QKeySequence(key));
    out->setToolTip(tr_text(about) + "  (" + key + ")");
    connect(out, &QAction::toggled, this, run);
    bar_->addAction(out);
    return out;
  };
  view_->addSeparator();
  toggle("srf-simulator.editor.show_bones", "srf-simulator.editor.about_bones", "B", [this](bool on) { stage_->set_bones(on); })->setChecked(true);
  toggle("srf-simulator.editor.only_origin", "srf-simulator.editor.about_origin", "O", [this](bool on) { stage_->set_origins(on); });
  auto* swing = toggle("srf-simulator.editor.swing", "srf-simulator.editor.about_swing", "P", [this](bool on) { timeline_->stop(), stage_->swing(on); });
  connect(stage_, &Stage::loaded, this, [this, swing] {
    swing->setEnabled(stage_->jointed());
    if (!stage_->jointed()) swing->setChecked(false);
  });

  add_shapes([this] {
    auto* label = new QLabel(tr_text("srf-simulator.editor.try_seed"));
    label->setContentsMargins(0, 0, 6, 0);
    shapes_->addWidget(label);
    try_ = new QSpinBox;  // ponytail: 2147483647 까지. 그 위의 seed 도 나머지는 같다
    try_->setRange(0, std::numeric_limits<int>::max()), try_->setFixedWidth(110);
    try_->setToolTip(tr_text("srf-simulator.editor.about_try_seed"));
    shapes_->addWidget(try_);
    shapes_->addWidget(dice([this] { try_->setValue(QRandomGenerator::global()->bounded(1, 10000)); }));
  });
  connect(try_, &QSpinBox::valueChanged, this, [this](int seed) { go(static_cast<std::uint32_t>(seed)); });
  connect(stage_, &Stage::loaded, this, [this] {
    if (shape_ > Documents::shapes_of(documents_.effective(path_)).size()) go(shape_);
    show_shapes();
  });
  add_language();
  show_document(path);
}

void ObjectWindow::look_like(const ObjectWindow& other) {
  setGeometry(other.geometry());
  go(other.shape_);
  choose(other.chosen_);
}

void ObjectWindow::go(std::uint32_t seed) {
  shape_ = seed % static_cast<std::uint32_t>(1 + Documents::shapes_of(documents_.effective(path_)).size());
  if (static_cast<std::uint32_t>(try_->value()) != seed) {
    const QSignalBlocker quiet(try_);
    try_->setValue(static_cast<int>(seed));
  }
  outline_->set_shape(shape_);
  stage_->set_shape(shape_);  // 다 읽으면 show_shapes
  choose(chosen_);
}

// ---- 시작 창 ----

MainWindow::MainWindow(Documents& documents, srf_engine::Node& node, const std::string& world) : DocumentWindow(documents, node, Whole::World) {
  resize(1480, 940);
  library_ = new Library(documents_);
  auto* files = new QDockWidget(tr_text("srf-simulator.editor.files"));
  files->setFeatures(QDockWidget::NoDockWidgetFeatures);
  files->setWidget(library_);
  addDockWidget(Qt::BottomDockWidgetArea, files);
  resizeDocks({files}, {270}, Qt::Vertical);

  const auto open_file = [this](const char* title, const char* folder) {
    QSettings settings;
    const QString last = settings.value("open_folder", qt((fs::path(documents_.paths().packages.at("srf_simulator")) / folder).string())).toString();
    const QString file = QFileDialog::getOpenFileName(this, tr_text(title), last, "YAML (*.yaml *.yml)");
    if (file.isEmpty()) return;
    settings.setValue("open_folder", QFileInfo(file).absolutePath());
    load(file.toStdString());
  };
  auto* open_world_action = file_->addAction(tr_text("srf-simulator.editor.open_world"), QKeySequence::Open, this, [open_file] { open_file("srf-simulator.editor.open_world", "worlds"); });
  auto* open_object_action = file_->addAction(tr_text("srf-simulator.editor.open_object"), QKeySequence("Ctrl+Shift+O"), this, [open_file] { open_file("srf-simulator.editor.open_object", "objects"); });
  auto* import_action = file_->addAction(tr_text("srf-simulator.editor.import"), QKeySequence("Ctrl+I"), this, [this] {
    QSettings settings;
#ifdef SRF_SIMULATOR_USD
    const QString kinds = "URDF · USD (*.urdf *.usd *.usda *.usdc *.usdz)";
#else
    const QString kinds = "URDF (*.urdf)";
#endif
    const QStringList files = QFileDialog::getOpenFileNames(this, tr_text("srf-simulator.editor.import"), settings.value("import_folder").toString(), kinds);
    if (!files.isEmpty()) settings.setValue("import_folder", QFileInfo(files.front()).absolutePath());
    for (const auto& file : files) (void)import_file(file.toStdString());
  });
  import_action->setIcon(QIcon::fromTheme("document-import"));
  file_->addAction(tr_text("srf-simulator.editor.add_textures"), this, [this] {
    QSettings settings;
    const QStringList files = QFileDialog::getOpenFileNames(this, tr_text("srf-simulator.editor.add_textures"), settings.value("texture_folder").toString(), "*.png *.jpg *.jpeg");
    if (files.isEmpty()) return;
    settings.setValue("texture_folder", QFileInfo(files.front()).absolutePath());
    add_pictures(files);
  });
  file_->addSeparator();
  auto* fresh = file_->addAction(tr_text("srf-simulator.editor.new_world"), QKeySequence::New, this, &MainWindow::new_world);
  file_->addAction(tr_text("srf-simulator.editor.new_object"), QKeySequence("Ctrl+Shift+N"), this, [this] {
    static int count = 0;
    const std::string path = (fs::temp_directory_path() / "srf_simulator_editor" / ("my_object" + (count++ == 0 ? std::string() : "_" + std::to_string(count)) + ".yaml")).string();
    (void)open_object(documents_.create(path, "body_type: dynamic\nmass: 1.0\nparts:\n  box_1: {shape: box, size: [0.2, 0.2, 0.2], color: [0.75, 0.5, 0.3], pose: {z: 0.1}}\n"));
  });
  file_->addSeparator();
  auto* save = file_->addAction(tr_text("srf-simulator.editor.save"), QKeySequence::Save, this, [this] { (void)save_with_question(this, documents_, path_); });
  file_->addAction(tr_text("srf-simulator.editor.save_as"), QKeySequence::SaveAs, this, [this] { (void)save_as_with_question(this, documents_, path_); });
  add_export();
  file_->addSeparator();
  file_->addAction(tr_text("srf-simulator.editor.packages"), this, &MainWindow::packages);
  file_->addSeparator();
  file_->addAction(tr_text("srf-simulator.editor.quit"), QKeySequence::Quit, this, [this] { close(); });
  fresh->setIcon(QIcon::fromTheme("document-new")), save->setIcon(QIcon::fromTheme("document-save"));
  open_world_action->setIcon(QIcon::fromTheme("document-open")), open_object_action->setIcon(QIcon::fromTheme("document-open"));
  auto* first = bar_->actions().front();
  bar_->insertActions(first, {fresh, open_world_action, save});  // 나머지는 메뉴에: 좁은 창에서도 플레이가 보이게
  bar_->insertSeparator(first);
  bar_->addWidget(motion_button());

  connect(stage_, &Stage::dropped, this, [this](const QString& path, double x, double y, double z) {
    guarded([&] {
      const std::string from = import_file(path.toStdString());
      if (from.empty()) return;
      const std::string file = documents_.open(from);
      if (is_world(documents_, file)) return open_world(file);
      place(file, {x, y, z});
      stage_->setFocus();
    });
  });
  connect(this, &DocumentWindow::open_wanted, this, [this](const QString& path) { (void)open_object(path.toStdString()); });
  connect(library_, &Library::pictures_dropped, this, &MainWindow::add_pictures);
  connect(stage_, &Stage::painted, this, [this](const QString& picture) { add_pictures({picture}); });
  connect(library_, &Library::activated, this, [this](const QString& path, bool world) {
    if (is_picture(path.toStdString())) return paint(path.toStdString(), chosen_);
    if (world) open_world(path.toStdString());
    else (void)open_object(path.toStdString());
  });
  connect(library_, &Library::menu_wanted, this, [this](const QString& path, bool world, const QPoint& at) {
    const std::string file = path.toStdString();
    QMenu menu(this);
    if (is_picture(file)) {
      menu.addAction(tr_text("srf-simulator.editor.put_on_chosen"), this, [this, file] { paint(file, chosen_); });
      if (Library::mine(file)) menu.addAction(tr_text("srf-simulator.editor.forget"), this, [this, file] { library_->forget(file); });
    } else if (world) {
      menu.addAction(tr_text("srf-simulator.editor.open"), this, [this, file] { open_world(file); });
    } else {
      menu.addAction(tr_text("srf-simulator.editor.place"), this, [this, file] { place(file, stage_->middle()); });
      menu.addAction(tr_text("srf-simulator.editor.edit_file"), this, [this, file] { (void)open_object(file); });
    }
    if (documents_.modified(file)) {
      menu.addSeparator();
      menu.addAction(tr_text("srf-simulator.editor.save"), this, [this, file] { (void)save_with_question(this, documents_, file); });
      menu.addAction(tr_text("srf-simulator.editor.revert"), this, [this, file] { documents_.revert(file); });
    }
    menu.exec(at);
  });
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { moved(from.toStdString(), to.toStdString()); });
  add_play();
  add_seed();
  add_language();
  world.empty() ? new_world() : open_world(world);
}

MainWindow* MainWindow::again() {
  auto* next = new MainWindow(documents_, node_, path_);
  next->setWindowState(windowState());
  next->show();
  next->setGeometry(geometry());
  next->choose(chosen_);
  for (const auto& [file, window] : std::map(windows_)) {
    if (auto* object = next->open_object(file)) object->look_like(*window);
    window->close();
  }
  hide();
  deleteLater();
  return next;
}

void MainWindow::write_seed(const QString& text) {
  guarded([&] {
    if (text.isEmpty()) return documents_.remove(path_, {"seed"});
    const Seed next = Seed::parse(text.toStdString());
    documents_.set(path_, {"seed"}, next.number ? Json(static_cast<double>(*next.number)) : Json("random"));
  });
}

void MainWindow::add_seed() {
  auto* seed = new QLineEdit;
  add_shapes([this, seed] {
    auto* name = new QLabel(tr_text("srf-simulator.editor.world_seed"));
    name->setContentsMargins(0, 0, 6, 0);
    shapes_->addWidget(name);
    seed->setObjectName("world_seed");
    seed->setFixedWidth(130), seed->setPlaceholderText(tr_text("srf-simulator.editor.seed_absent"));
    seed->setToolTip(tr_text("srf-simulator.editor.about_world_seed"));
    shapes_->addWidget(seed);
    shapes_->addWidget(dice([this] { write_seed(QString::number(QRandomGenerator::global()->bounded(1, 10000))); }));
  });
  const auto show = [this, seed] {
    if (path_.empty()) return;
    try {
      const Json now = documents_.effective(path_)["seed"];
      if (!seed->hasFocus() || !seed->isModified()) seed->setText(now.is_null() ? QString() : now.is_string() ? qt(now.as_string()) : QString::number(now.as_double(), 'f', 0));
      const std::uint32_t number = now.is_null() ? 0U : now.is_string() ? stage_->drawn() : static_cast<std::uint32_t>(now.as_double());
      const auto at = number % static_cast<std::uint32_t>(1 + Documents::shapes_of(documents_.effective(path_)).size());
      if (at != shape_) shape_ = at, outline_->set_shape(at), choose(chosen_);
      show_shapes();
    } catch (const std::exception&) {  // 읽히지 않는 글: 화면이 까닭을 말한다
    }
  };
  connect(seed, &QLineEdit::editingFinished, this, [this, seed, show] {
    if (seed->isModified()) seed->setModified(false), write_seed(seed->text().trimmed());
    show();
  });
  connect(&documents_, &Documents::changed, this, show);
  connect(stage_, &Stage::loaded, this, show);
  connect(stage_, &Stage::stopped, shapes_, [this] { shapes_->setEnabled(true); });
  connect(stage_, &Stage::played, shapes_, [this] { shapes_->setEnabled(false); });  // 도는 동안에는 고치지 않는다
}

void MainWindow::go(std::uint32_t at) {  // 보이는 배치 = 이 월드가 켜질 배치: 월드의 seed 를 적는다
  if (at != shape_) write_seed(at == 0 ? QString() : QString::number(at));
}

void MainWindow::add_play() {
  const auto spread = [this] {
    auto* out = new QWidget;
    out->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    bar_->addWidget(out);
  };
  spread();
  auto* menu = menuBar()->addMenu(tr_text("srf-simulator.editor.run"));
  auto* play = menu->addAction("▶  " + tr_text("srf-simulator.editor.play"));
  play->setShortcut(QKeySequence("Ctrl+P"));
  play->setToolTip(QString("%1  (%2)").arg(tr_text("srf-simulator.editor.about_play"), play->shortcut().toString(QKeySequence::NativeText)));
  auto* pause = menu->addAction("❚❚  " + tr_text("srf-simulator.editor.pause"));
  pause->setShortcut(QKeySequence(Qt::Key_Space));
  pause->setCheckable(true), pause->setEnabled(false);
  auto* god = menu->addAction(stage_->god()->text());  // 멈춰 있을 때 누르면 플레이부터 한다. 글쇠 G 는 도는 동안만 (아니면 옮기기)
  god->setCheckable(true), god->setToolTip(stage_->god()->toolTip());
  addAction(stage_->god());
  connect(stage_->god(), &QAction::toggled, god, &QAction::setChecked);
  connect(god, &QAction::triggered, this, [this, play, god](bool on) {
    if (on && !stage_->playing()) play->trigger();
    stage_->god()->setChecked(on && stage_->playing());
    god->setChecked(stage_->god()->isChecked());
  });
  bar_->addActions({play, pause, god});
  bar_->widgetForAction(play)->setObjectName("play");
  auto* speed = new QComboBox;
  speed->setToolTip(tr_text("srf-simulator.editor.speed"));
  for (const double one : {0.25, 0.5, 1.0, 2.0, 5.0, 10.0}) speed->addItem(QString::number(one) + "×", one);
  speed->setCurrentIndex(2);
  bar_->addWidget(speed);
  auto* clock = new QLabel;
  clock->setObjectName("clock");
  clock->setFixedWidth(70);
  bar_->addWidget(clock);
  spread();

  const auto pace = [speed, pause] { return pause->isChecked() ? 0.0 : speed->currentData().toDouble(); };
  connect(speed, &QComboBox::activated, stage_, [this, pace] { stage_->set_speed(pace()); });
  connect(pause, &QAction::toggled, stage_, [this, pace] { stage_->set_speed(pace()); });
  connect(stage_, &Stage::played, clock, [clock](double seconds) { clock->setText(QString::number(seconds, 'f', 1) + " s"); });
  const auto show = [this, play, pause, clock](bool on) {  // 도는 동안에는 고치지 않는다: 고르고, 둘러보고, 밀어 본다
    play->setText(on ? "■  " + tr_text("srf-simulator.editor.stop") : "▶  " + tr_text("srf-simulator.editor.play"));
    auto* button = bar_->widgetForAction(play);
    button->setProperty("on", on);
    button->style()->unpolish(button), button->style()->polish(button);
    pause->setChecked(false), pause->setEnabled(on);
    if (!on) clock->clear();
    for (auto* action : edit_->actions()) action->setEnabled(!on);
    for (QWidget* widget : {static_cast<QWidget*>(inspector_), static_cast<QWidget*>(text_), static_cast<QWidget*>(library_)}) widget->setEnabled(!on);
    statusBar()->showMessage(tr_text(on ? "srf-simulator.editor.how_to_play" : "srf-simulator.editor.how_to_edit"));
  };
  connect(play, &QAction::triggered, this, [this, show, pace] {
    if (stage_->playing()) return stage_->stop();
    QApplication::setOverrideCursor(Qt::WaitCursor);
    timeline_->stop(), timeline_->setEnabled(false);
    const bool on = stage_->play(pace());
    if (!on) timeline_->setEnabled(true);
    QApplication::restoreOverrideCursor();
    if (!on) return;
    show(true);
    if (auto* view = stage_->findChild<QWidget*>()) view->setFocus();  // 조종 키가 바로 듣게
  });
  connect(stage_, &Stage::stopped, this, [show] { show(false); });
}

void MainWindow::new_world() {
  static int count = 0;
  const std::string path = (fs::temp_directory_path() / "srf_simulator_editor" / ("my_world" + (count++ == 0 ? std::string() : "_" + std::to_string(count)) + ".yaml")).string();
  open_world(documents_.create(path, "objects: {}\n"));
}

void MainWindow::add_pictures(const QStringList& files) {
  for (const auto& file : files) {
    const std::string path = file.toStdString();
    if (!Library::mine(path) && path.rfind(documents_.paths().packages.at("srf_simulator"), 0) != 0) library_->show_file(path);
  }
}

std::string MainWindow::import_file(const std::string& file) {
  const bool urdf = robots::is_urdf(file);
#ifdef SRF_SIMULATOR_USD
  if (!urdf && !is_usd(file)) return file;
#else
  if (!urdf) return file;
#endif
  const std::string folder = QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath("srf-simulator/objects").toStdString();
  robots::UrdfConversion done;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  try {
    if (urdf) done = robots::import_urdf(file, folder, documents_.paths());
#ifdef SRF_SIMULATOR_USD
    if (!urdf) {
      auto made = import_usd(file, folder);
      done = {std::move(made.file), std::move(made.notes)};
    }
#endif
  } catch (const std::exception& error) {
    QApplication::restoreOverrideCursor();
    say_error(this, error);
    return {};
  }
  QApplication::restoreOverrideCursor();
  library_->show_file(documents_.open(done.file));
  statusBar()->showMessage(qt(i18n::text("srf-simulator.editor.imported", stem(done.file).toStdString(), folder)), 15000);
  if (!done.notes.empty()) {
    QStringList lines;
    for (const auto& note : done.notes) lines << "• " + qt(note);
    QMessageBox::information(this, stem(done.file), lines.join("\n"));
  }
  return done.file;
}

void MainWindow::load(const std::string& file) {
  try {
    const std::string path = documents_.open(file);
    const bool world = is_world(documents_, path);
    library_->show_file(path);
    if (world) return open_world(path);
    statusBar()->showMessage(qt(i18n::text("srf-simulator.editor.loaded", stem(path).toStdString())), 8000);
  } catch (const std::exception& error) {
    say_error(this, error);
  }
}

void MainWindow::open(const std::string& given) {
  const std::string file = import_file(given);
  if (file.empty()) return;
  if (file != given) return (void)open_object(file);
  load(file);
  try {
    if (!is_world(documents_, file)) (void)open_object(file);
  } catch (const std::exception&) {  // load 가 말했다
  }
}

void MainWindow::open_world(const std::string& path) {
  std::string file;
  try {
    file = documents_.open(path);
    if (documents_.effective(file).contains("parts")) throw i18n::Error("srf-simulator.editor.not_a_world", file.c_str());
  } catch (const std::exception& error) {
    return say_error(this, error);
  }
  QApplication::setOverrideCursor(Qt::WaitCursor);
  show_document(file);
  library_->set_open(file);
  QApplication::restoreOverrideCursor();
}

ObjectWindow* MainWindow::open_object(const std::string& path) {
  try {
    const std::string file = documents_.open(path);
    if (const auto found = windows_.find(file); found != windows_.end()) {
      found->second->raise();
      found->second->activateWindow();
      return found->second;
    }
    auto* window = new ObjectWindow(documents_, node_, file);
    windows_[file] = window;
    connect(window, &DocumentWindow::language_wanted, this, &DocumentWindow::language_wanted);
    connect(window, &DocumentWindow::open_wanted, this, [this](const QString& other) { (void)open_object(other.toStdString()); });
    connect(window, &QObject::destroyed, this, [this, window] { std::erase_if(windows_, [&](const auto& entry) { return entry.second == window; }); });
    window->show();
    return window;
  } catch (const std::exception& error) {
    say_error(this, error);
    return nullptr;
  }
}

void MainWindow::moved(const std::string& from, const std::string& to) {
  if (const auto found = windows_.find(from); found != windows_.end()) {
    auto* window = found->second;
    windows_.erase(found);
    windows_[to] = window;
  }
  library_->show_file(to);
  if (path_ == to || path_ == from) return library_->set_open(to);
  // 월드가 앞 파일을 쓰고 있었다: 새 파일로 바꿀까
  if (const int uses = documents_.uses(path_, from); uses > 0) {
    const auto answer = QMessageBox::question(this, qApp->applicationDisplayName(), qt(i18n::text("srf-simulator.editor.use_the_new_file", uses, stem(from).toStdString(), stem(to).toStdString())));
    if (answer == QMessageBox::Yes) (void)documents_.retarget(path_, from, to);
  }
}

void MainWindow::place(const std::string& object, const render::Vec3& at) {
  guarded([&] {
    const std::string kind = fs::path(object).stem().string();
    const Json& all = documents_.effective(documents_.open(object));
    const bool robot = all.contains("drive") || all.contains("arm") || all.contains("legs") || all.contains("fly");
    Keys to = robot ? Keys{} : shape_at({});  // 로봇은 모든 배치에
    to.push_back(robot ? "robots" : "objects");
    const std::string name = free_name(to, kind), tag = "place " + name;
    to.push_back(name);
    const auto file = [this](const std::string& path) { return Json(srf_engine::portable_path(path, path_, documents_.paths())); };
    Json entry = Json::object(), pose = Json::object();
    entry["extends"] = file(object);
    pose["x"] = at.x, pose["y"] = at.y;
    if (at.z > 0.0 && !stands_on_floor(documents_.effective(documents_.open(object)))) pose["z"] = at.z;
    entry["pose"] = pose;
    if (!documents_.effective(documents_.open(object))["joint"].is_null()) entry["joint"] = Json();  // 서랍처럼 다른 물건에 붙이는 것: 붙임을 풀고 따로 놓는다
    documents_.set(path_, to, entry, tag);
    try {  // 이것 때문에 (또는 전부터) 월드가 읽히지 않으면 놓지 않고 까닭을 말한다: 목록에만 있고 안 보이면 까닭을 모른다
      (void)WorldConfig::load(path_, documents_.paths(), documents_.texts());
    } catch (const std::exception& error) {
      documents_.undo(path_);
      return say_error(this, error);
    }
    choose(to);
  });
}

void MainWindow::packages() {
  QDialog dialog(this);
  dialog.setWindowTitle(tr_text("srf-simulator.editor.packages"));
  dialog.resize(720, 320);
  auto* table = new QTableWidget(0, 2);
  table->setHorizontalHeaderLabels({tr_text("srf-simulator.editor.package_name"), tr_text("srf-simulator.editor.package_folder")});
  table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  table->setSelectionBehavior(QAbstractItemView::SelectRows);
  const auto row = [table](const QString& name, const QString& folder, bool fixed) {
    const int at = table->rowCount();
    table->insertRow(at);
    for (int column = 0; column < 2; ++column) {
      auto* item = new QTableWidgetItem(column == 0 ? name : folder);
      if (fixed) item->setFlags(Qt::NoItemFlags);
      table->setItem(at, column, item);
    }
  };
  for (const auto& [name, folder] : documents_.paths().packages) row(qt(name), qt(folder), name == "srf_simulator");
  auto* note = new QLabel(tr_text("srf-simulator.editor.about_packages"));
  note->setWordWrap(true);
  auto* add = new QPushButton(tr_text("srf-simulator.editor.add_folder"));
  auto* drop = new QPushButton(tr_text("srf-simulator.editor.remove"));
  auto* done = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  auto* buttons = new QHBoxLayout;
  buttons->addWidget(add), buttons->addWidget(drop), buttons->addStretch(), buttons->addWidget(done);
  auto* column = new QVBoxLayout(&dialog);
  column->addWidget(note), column->addWidget(table), column->addLayout(buttons);
  connect(add, &QPushButton::clicked, &dialog, [&] {
    const QString folder = QFileDialog::getExistingDirectory(&dialog, tr_text("srf-simulator.editor.add_folder"));
    if (!folder.isEmpty()) row(QFileInfo(folder).fileName().replace(' ', '_'), folder, false);
  });
  connect(drop, &QPushButton::clicked, &dialog, [table] { if (table->currentRow() >= 0 && table->item(table->currentRow(), 0)->flags() != Qt::NoItemFlags) table->removeRow(table->currentRow()); });
  connect(done, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  connect(done, &QDialogButtonBox::accepted, &dialog, [&] {
    Packages next{{"srf_simulator", documents_.paths().packages.at("srf_simulator")}};
    QVariantMap saved;
    for (int at = 0; at < table->rowCount(); ++at) {
      const QString name = table->item(at, 0)->text().trimmed(), folder = table->item(at, 1)->text().trimmed();
      if (table->item(at, 0)->flags() == Qt::NoItemFlags) continue;
      const bool fine = !name.isEmpty() && !name.contains('/') && fs::is_directory(folder.toStdString()) && next.emplace(name.toStdString(), folder.toStdString()).second;
      if (!fine) {
        table->selectRow(at);
        QMessageBox::warning(&dialog, dialog.windowTitle(), qt(i18n::text("srf-simulator.editor.bad_package", name.toStdString(), folder.toStdString())));
        return;
      }
      saved[name] = folder;
    }
    QSettings().setValue("packages", saved);
    documents_.set_packages(next);
    dialog.accept();
  });
  dialog.exec();
}

void MainWindow::closeEvent(QCloseEvent* event) {
  const auto changed = documents_.modified();
  if (!changed.empty()) {
    QStringList names;
    for (const auto& path : changed) names << "· " + stem(path);
    QMessageBox box(QMessageBox::Warning, tr_text("srf-simulator.editor.quit"), tr_text("srf-simulator.editor.not_saved"), QMessageBox::NoButton, this);
    box.setInformativeText(names.join('\n'));
    const auto* leave = box.addButton(tr_text("srf-simulator.editor.quit_without_saving"), QMessageBox::DestructiveRole);
    box.addButton(tr_text("srf-simulator.editor.cancel"), QMessageBox::RejectRole);
    box.exec();
    if (box.clickedButton() != leave) return event->ignore();
  }
  event->accept();
  QApplication::closeAllWindows();
}

}  // namespace srf_simulator::editor
