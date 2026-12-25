#include "windows.hpp"

#include <QAction>
#include <QApplication>
#include <QCloseEvent>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDockWidget>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QTimer>
#include <QToolBar>
#include <QTreeWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <filesystem>
#include <functional>
#include <set>
#include <tuple>

#include "properties.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/yaml.hpp"
#include "stage.hpp"

namespace srf_simulator::editor {

namespace fs = std::filesystem;
namespace i18n = srf_engine::i18n;
using srf_engine::Json;

namespace {
constexpr int kPath = Qt::UserRole, kKind = Qt::UserRole + 1, kName = Qt::UserRole + 2;
enum Kind { kGroup, kWorldFile, kObjectFile };
const QColor kChanged(224, 122, 20);

QString tr_text(const char* key) { return QString::fromUtf8(i18n::tr(key)); }
QString qt(const std::string& text) { return QString::fromStdString(text); }
QString stem(const std::string& path) { return qt(fs::path(path).stem().string()); }
void say_error(QWidget* parent, const std::exception& error) { QMessageBox::warning(parent, qApp->applicationDisplayName(), qt(i18n::local_message(error))); }

QLabel* problem_label() {
  auto* label = new QLabel;
  label->setWordWrap(true);
  label->setTextInteractionFlags(Qt::TextSelectableByMouse);
  label->setStyleSheet("background: #b3261e; color: white; padding: 6px;");
  label->hide();
  return label;
}
void show_problem(QLabel* label, const QString& why) {
  label->setText(why);
  label->setVisible(!why.isEmpty());
}

// 월드 파일인가 물건 파일인가: 폴더가 아니라 글을 본다
bool is_world(Documents& documents, const std::string& path) {
  const Json all = documents.effective(documents.open(path));
  const bool object = all.contains("parts") || all.contains("shape") || all.contains("body_type") || all.contains("urdf") || all.contains("one_of");
  return !object && (all.contains("objects") || all.contains("robots") || all.contains("lighting") || all.contains("gravity") || all.contains("ground"));
}
}  // namespace

std::string save_as_with_question(QWidget* parent, Documents& documents, const std::string& path) {
  QSettings settings;
  const QString folder = documents.on_disk(path) && !documents.built_in(path)
                             ? QFileInfo(qt(path)).absolutePath()
                             : settings.value("save_folder", QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).toString();
  const QString file = QFileDialog::getSaveFileName(parent, tr_text("srf-simulator.editor.save_as"), QDir(folder).filePath(stem(path) + ".yaml"), "YAML (*.yaml)");
  if (file.isEmpty()) return {};
  settings.setValue("save_folder", QFileInfo(file).absolutePath());
  try {
    return documents.save_as(path, file.toStdString());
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

// ---- 물건 창 ----

ObjectWindow::ObjectWindow(Documents& documents, srf_engine::Node& node, std::string path, QWidget* parent)
    : QMainWindow(parent), documents_(documents), path_(std::move(path)) {
  setAttribute(Qt::WA_DeleteOnClose);
  resize(1180, 760);
  stage_ = new Stage(documents_, node, Stage::Kind::Object);
  problem_ = problem_label();
  auto* middle = new QWidget;
  auto* column = new QVBoxLayout(middle);
  column->setContentsMargins(0, 0, 0, 0), column->setSpacing(0);
  column->addWidget(stage_, 1), column->addWidget(problem_);
  setCentralWidget(middle);

  properties_ = new Properties(documents_, Whole::Object);
  text_ = new QPlainTextEdit;
  text_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  text_->setLineWrapMode(QPlainTextEdit::NoWrap);
  auto* tabs = new QTabWidget;
  tabs->addTab(properties_, tr_text("srf-simulator.editor.fields"));
  tabs->addTab(text_, "YAML");
  auto* dock = new QDockWidget(tr_text("srf-simulator.editor.fields"));
  dock->setFeatures(QDockWidget::DockWidgetMovable);
  dock->setTitleBarWidget(new QWidget);
  dock->setWidget(tabs);
  addDockWidget(Qt::RightDockWidgetArea, dock);
  resizeDocks({dock}, {430}, Qt::Horizontal);

  auto* bar = addToolBar(QString());
  bar->setMovable(false);
  bar->addAction(tr_text("srf-simulator.editor.save"), QKeySequence::Save, this, [this] { (void)save_with_question(this, documents_, path_); });
  bar->addAction(tr_text("srf-simulator.editor.save_as"), QKeySequence::SaveAs, this, [this] { (void)save_as_with_question(this, documents_, path_); });
  bar->addSeparator();
  bar->addAction(tr_text("srf-simulator.editor.undo"), QKeySequence::Undo, this, [this] { documents_.undo(path_); });
  bar->addAction(tr_text("srf-simulator.editor.redo"), QKeySequence::Redo, this, [this] { documents_.redo(path_); });
  bar->addSeparator();
  bar->addAction(tr_text("srf-simulator.editor.see_all"), this, [this] { stage_->look_at_all(); });
  auto* shape_name = new QLabel("  " + tr_text("srf-simulator.editor.shape_seed") + " ");
  shape_ = new QSpinBox;
  const auto* shape_label = bar->addWidget(shape_name);
  const auto* shape_box = bar->addWidget(shape_);
  connect(shape_, &QSpinBox::valueChanged, this, [this](int seed) { stage_->set_shape(static_cast<std::uint32_t>(seed)); });
  connect(stage_, &Stage::loaded, this, [this, shape_label, shape_box] {
    shape_->setMaximum(stage_->shapes() - 1);
    const_cast<QAction*>(shape_label)->setVisible(stage_->shapes() > 1), const_cast<QAction*>(shape_box)->setVisible(stage_->shapes() > 1);
  });

  connect(stage_, &Stage::failed, this, [this](const QString& why) { show_problem(problem_, why); });
  connect(properties_, &Properties::failed, this, [this](const QString& why) { show_problem(problem_, why); });
  connect(stage_, &Stage::selected, properties_, &Properties::select);
  connect(properties_, &Properties::selected, this, [this](Keys at) {  // 부품 안의 칸을 고르면 그 부품을
    while (!at.empty() && (at.size() < 2 || at[at.size() - 2] == "one_of" || !names_things(at[at.size() - 2]))) at.pop_back();
    stage_->select(at);
  });

  // 글 탭: 치는 동안 0.4 초 쉬면 반영한다
  auto* typed = new QTimer(this);
  typed->setSingleShot(true), typed->setInterval(400);
  connect(text_, &QPlainTextEdit::textChanged, typed, qOverload<>(&QTimer::start));
  connect(typed, &QTimer::timeout, this, [this] { documents_.set_text(path_, text_->toPlainText().toStdString(), "typing"); });
  const auto show_text = [this, typed] {
    show_title();
    if (const QString now = qt(documents_.text(path_)); now != text_->toPlainText()) {
      text_->setPlainText(now);
      typed->stop();
    }
  };
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });
  connect(&documents_, &Documents::changed, this, show_text);

  statusBar()->showMessage(tr_text("srf-simulator.editor.how_to_edit"));
  properties_->show_document(path_);
  stage_->show_document(path_);
  show_text();
}

void ObjectWindow::show_title() {
  setWindowTitle(QString("%1%2").arg(stem(path_), documents_.modified(path_) ? "  ● " + tr_text("srf-simulator.editor.modified") : QString()));
}

// ---- 시작 창 ----

MainWindow::MainWindow(Documents& documents, srf_engine::Node& node) : documents_(documents), node_(node) {
  resize(1440, 900);
  menuBar()->setNativeMenuBar(false);  // 어느 컴퓨터에서나 창 위쪽에
  auto* menu = menuBar()->addMenu(tr_text("srf-simulator.editor.menu"));
  const auto open_file = [this](const char* title, const char* folder) {
    const QString file = QFileDialog::getOpenFileName(this, tr_text(title), qt((fs::path(documents_.packages().at("srf_simulator")) / folder).string()), "YAML (*.yaml *.yml)");
    if (!file.isEmpty()) load(file.toStdString());
  };
  menu->addAction(tr_text("srf-simulator.editor.open_world"), QKeySequence::Open, this, [open_file] { open_file("srf-simulator.editor.open_world", "worlds"); });
  menu->addAction(tr_text("srf-simulator.editor.open_object"), QKeySequence("Ctrl+Shift+O"), this, [open_file] { open_file("srf-simulator.editor.open_object", "objects"); });
  menu->addSeparator();
  menu->addAction(tr_text("srf-simulator.editor.new_world"), QKeySequence::New, this, &MainWindow::new_world);
  menu->addAction(tr_text("srf-simulator.editor.new_object"), QKeySequence("Ctrl+Shift+N"), this, [this] {
    static int count = 0;
    const std::string path = (fs::temp_directory_path() / "srf_simulator_editor" / ("my_object" + (count++ == 0 ? std::string() : "_" + std::to_string(count)) + ".yaml")).string();
    (void)open_object(documents_.create(path, "body_type: dynamic\nmass: 1.0\nparts:\n  box_1: {shape: box, size: [0.2, 0.2, 0.2], color: [0.75, 0.5, 0.3]}\n"));
  });
  menu->addSeparator();
  menu->addAction(tr_text("srf-simulator.editor.save"), QKeySequence::Save, this, [this] { (void)save_with_question(this, documents_, world_); });
  menu->addAction(tr_text("srf-simulator.editor.save_as"), QKeySequence::SaveAs, this, [this] { (void)save_as_with_question(this, documents_, world_); });
  menu->addSeparator();
  menu->addAction(tr_text("srf-simulator.editor.packages"), this, &MainWindow::packages);
  menu->addSeparator();
  menu->addAction(tr_text("srf-simulator.editor.quit"), QKeySequence::Quit, this, [this] { close(); });
  auto* edit = menuBar()->addMenu(tr_text("srf-simulator.editor.edit"));
  edit->addAction(tr_text("srf-simulator.editor.undo"), QKeySequence::Undo, this, [this] { documents_.undo(world_); });
  edit->addAction(tr_text("srf-simulator.editor.redo"), QKeySequence::Redo, this, [this] { documents_.redo(world_); });
  edit->addAction(tr_text("srf-simulator.editor.see_all"), this, [this] { stage_->look_at_all(); });

  stage_ = new Stage(documents_, node_, Stage::Kind::World);
  problem_ = problem_label();
  auto* middle = new QWidget;
  auto* column = new QVBoxLayout(middle);
  column->setContentsMargins(0, 0, 0, 0), column->setSpacing(0);
  column->addWidget(stage_, 1), column->addWidget(problem_);
  setCentralWidget(middle);

  // 왼쪽: 열 수 있는 파일
  files_ = new QTreeWidget;
  files_->setHeaderHidden(true);
  find_ = new QLineEdit;
  find_->setPlaceholderText(tr_text("srf-simulator.editor.find"));
  find_->setClearButtonEnabled(true);
  auto* open = new QPushButton(tr_text("srf-simulator.editor.open"));
  auto* put = new QPushButton(tr_text("srf-simulator.editor.place"));
  auto* left = new QWidget;
  auto* rows = new QVBoxLayout(left);
  auto* buttons = new QHBoxLayout;
  buttons->addWidget(open), buttons->addWidget(put);
  rows->addWidget(find_), rows->addWidget(files_), rows->addLayout(buttons);
  auto* files = new QDockWidget(tr_text("srf-simulator.editor.files"));
  files->setFeatures(QDockWidget::NoDockWidgetFeatures);
  files->setWidget(left);
  addDockWidget(Qt::LeftDockWidgetArea, files);
  const auto enable = [this, open, put] {
    const auto* item = files_->currentItem();
    const int kind = item != nullptr ? item->data(0, kKind).toInt() : kGroup;
    open->setEnabled(kind != kGroup), put->setEnabled(kind == kObjectFile);
    open->setText(tr_text(kind == kObjectFile ? "srf-simulator.editor.open_edit" : "srf-simulator.editor.open"));
  };
  enable();
  connect(files_, &QTreeWidget::currentItemChanged, this, enable);
  connect(files_, &QTreeWidget::itemActivated, this, [this](QTreeWidgetItem* item) { open_item(item); });
  connect(open, &QPushButton::clicked, this, [this] { open_item(files_->currentItem()); });
  connect(put, &QPushButton::clicked, this, [this] { place(picked()); });
  connect(find_, &QLineEdit::textChanged, this, [this](const QString& words) {
    for (QTreeWidgetItemIterator it(files_, QTreeWidgetItemIterator::NoChildren); *it != nullptr; ++it) (*it)->setHidden(!(*it)->data(0, kName).toString().contains(words, Qt::CaseInsensitive));
  });
  files_->setContextMenuPolicy(Qt::ActionsContextMenu);
  const auto context = [this](const char* key, std::function<void()> run) {
    auto* action = new QAction(tr_text(key), files_);
    connect(action, &QAction::triggered, this, [this, run] { if (!picked().empty()) run(); });
    files_->addAction(action);
  };
  context("srf-simulator.editor.open", [this] { open_item(files_->currentItem()); });
  context("srf-simulator.editor.save", [this] { if (documents_.modified(picked())) (void)save_with_question(this, documents_, picked()); });
  context("srf-simulator.editor.revert", [this] { if (documents_.modified(picked()) && documents_.on_disk(picked())) documents_.revert(picked()); });

  // 오른쪽: 월드에 놓인 것과 고른 것의 칸
  things_ = new QListWidget;
  properties_ = new Properties(documents_, Whole::World);
  auto* drop = new QPushButton(tr_text("srf-simulator.editor.take_away"));
  auto* name = new QPushButton(tr_text("srf-simulator.editor.rename"));
  auto* change = new QPushButton(tr_text("srf-simulator.editor.edit_file"));
  auto* right = new QWidget;
  auto* cells = new QVBoxLayout(right);
  auto* tools = new QHBoxLayout;
  tools->addWidget(change), tools->addWidget(name), tools->addWidget(drop);
  cells->addWidget(things_, 2), cells->addLayout(tools), cells->addWidget(properties_, 3);
  auto* things = new QDockWidget(tr_text("srf-simulator.editor.in_the_world"));
  things->setFeatures(QDockWidget::NoDockWidgetFeatures);
  things->setWidget(right);
  addDockWidget(Qt::RightDockWidgetArea, things);
  resizeDocks({files, things}, {270, 400}, Qt::Horizontal);

  const auto thing = [this] { return things_->currentItem() != nullptr ? things_->currentItem()->data(kPath).toString().toStdString() : std::string(); };
  const auto guarded = [this](const std::function<void()>& what) {
    try {
      what();
    } catch (const std::exception& error) {
      show_problem(problem_, qt(i18n::local_message(error)));
    }
  };
  connect(things_, &QListWidget::currentItemChanged, this, [this, thing, change, name, drop] {
    const std::string chosen = thing();
    const Keys at = chosen.empty() ? Keys{} : Keys{"objects", chosen};
    stage_->select(at);
    properties_->show_document(world_, at, chosen.empty() ? std::set<std::string>{"objects"} : std::set<std::string>{});
    for (auto* button : {change, name, drop}) button->setEnabled(!chosen.empty());
  });
  connect(stage_, &Stage::selected, this, [this](const Keys& at) {
    const QString wanted = at.size() > 1 ? qt(at[1]) : QString();
    for (int row = 0; row < things_->count(); ++row) if (things_->item(row)->data(kPath).toString() == wanted) things_->setCurrentRow(row);
  });
  connect(drop, &QPushButton::clicked, this, [this, thing, guarded] { if (const auto chosen = thing(); !chosen.empty()) guarded([&] {
    const std::string tag = "take away " + chosen;  // 되돌리기는 한 번에
    for (const auto& robot : robots_of(chosen)) documents_.remove(world_, {"robots", robot}, tag);
    documents_.remove(world_, {"objects", chosen}, tag);
  }); });
  connect(name, &QPushButton::clicked, this, [this, thing, guarded] {
    const auto chosen = thing();
    const std::string next = QInputDialog::getText(this, tr_text("srf-simulator.editor.rename"), tr_text("srf-simulator.editor.new_name"), QLineEdit::Normal, qt(chosen)).trimmed().toStdString();
    if (chosen.empty() || next.empty() || next == chosen) return;
    guarded([&] {
      const std::string tag = "rename " + chosen + " " + next;
      for (const auto& robot : robots_of(chosen)) documents_.set(world_, {"robots", robot, "object"}, Json(next), tag);
      documents_.rename(world_, {"objects", chosen}, next, tag);
      stage_->select({"objects", next});
    });
  });
  const auto edit_file = [this, thing, guarded] {  // 놓인 물건이 물려받는 파일을 연다
    guarded([&] {
      const Json extends = documents_.written(world_)["objects"][thing()]["extends"];
      if (!extends.is_string()) throw i18n::Error("srf-simulator.editor.no_file_of_its_own", thing().c_str());
      (void)open_object(srf_engine::yaml::resolve_path(extends.as_string(), world_, documents_.packages()));
    });
  };
  connect(change, &QPushButton::clicked, this, edit_file);
  connect(things_, &QListWidget::itemActivated, this, edit_file);

  connect(stage_, &Stage::failed, this, [this](const QString& why) { show_problem(problem_, why); });
  connect(properties_, &Properties::failed, this, [this](const QString& why) { show_problem(problem_, why); });
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { moved(from.toStdString(), to.toStdString()); });
  connect(&documents_, &Documents::changed, this, [this](const QString& path) {
    if (path.isEmpty()) list_files();
    mark_modified();
    list_things();
    show_title();
  });
  statusBar()->showMessage(tr_text("srf-simulator.editor.how_to_edit"));
  list_files();
  new_world();
}

void MainWindow::new_world() {
  static int count = 0;
  const std::string path = (fs::temp_directory_path() / "srf_simulator_editor" / ("my_world" + (count++ == 0 ? std::string() : "_" + std::to_string(count)) + ".yaml")).string();
  open_world(documents_.create(path, "objects: {}\n"));
}

void MainWindow::load(const std::string& file) {
  try {
    const std::string path = documents_.open(file);
    const bool world = is_world(documents_, path);
    remember(path);
    if (world) return open_world(path);
    find_->clear();
    for (QTreeWidgetItemIterator it(files_); *it != nullptr; ++it) {
      if ((*it)->data(0, kPath).toString().toStdString() != path) continue;
      files_->setCurrentItem(*it);  // 접힌 묶음도 펴진다
      files_->scrollToItem(*it);
    }
    statusBar()->showMessage(qt(i18n::text("srf-simulator.editor.loaded", stem(path).toStdString())));
  } catch (const std::exception& error) {
    say_error(this, error);
  }
}

void MainWindow::open(const std::string& file) {
  try {
    const std::string path = documents_.open(file);
    const bool world = is_world(documents_, path);
    remember(path);
    if (world) open_world(path);
    else (void)open_object(path);
  } catch (const std::exception& error) {
    say_error(this, error);
  }
}

void MainWindow::open_world(const std::string& path) {
  try {
    world_ = documents_.open(path);
    if (documents_.effective(world_).contains("parts")) throw i18n::Error("srf-simulator.editor.not_a_world", world_.c_str());
  } catch (const std::exception& error) {
    return say_error(this, error);
  }
  QApplication::setOverrideCursor(Qt::WaitCursor);
  stage_->show_document(world_);
  things_->setCurrentItem(nullptr);
  list_things();
  properties_->show_document(world_, {}, {"objects"});
  QApplication::restoreOverrideCursor();
  show_title();
  mark_modified();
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
    connect(window, &QObject::destroyed, this, [this, window] { std::erase_if(windows_, [&](const auto& entry) { return entry.second == window; }); });
    window->show();
    mark_modified();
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
  remember(to);
  if (world_ == from) {
    world_ = to;
    properties_->show_document(world_, {}, {"objects"});
    return;
  }
  // 월드가 앞 파일을 쓰고 있었다: 새 파일로 바꿀까
  if (const int uses = documents_.uses(world_, from); uses > 0) {
    const auto answer = QMessageBox::question(this, qApp->applicationDisplayName(), qt(i18n::text("srf-simulator.editor.use_the_new_file", uses, stem(from).toStdString(), stem(to).toStdString())));
    if (answer == QMessageBox::Yes) (void)documents_.retarget(world_, from, to);
  }
}

void MainWindow::list_files() {
  const std::string now = picked();
  files_->clear();
  const auto group = [](QTreeWidgetItem* parent, const QString& name, bool open) {
    auto* item = new QTreeWidgetItem(parent, {name});
    item->setExpanded(open);
    return item;
  };
  const auto add = [&](QTreeWidgetItem* parent, const std::string& path, Kind kind) {
    auto* item = new QTreeWidgetItem(parent, {stem(path)});
    item->setData(0, kPath, qt(fs::weakly_canonical(path).string())), item->setData(0, kKind, kind), item->setData(0, kName, stem(path));
    item->setToolTip(0, qt(path));
    if (item->data(0, kPath).toString().toStdString() == now) files_->setCurrentItem(item);
  };
  // 내가 연 파일 (package 밖): 맨 위에
  std::vector<std::string> worlds, objects;
  for (const auto& path : QSettings().value("files").toStringList()) {
    if (!fs::exists(path.toStdString())) continue;
    bool world = true;  // 지금은 읽히지 않는 글: 월드로 열어 까닭을 보게 둔다
    try {
      world = is_world(documents_, path.toStdString());
    } catch (const std::exception&) {
    }
    (world ? worlds : objects).push_back(path.toStdString());
  }
  if (!worlds.empty() || !objects.empty()) {
    auto* own = group(files_->invisibleRootItem(), tr_text("srf-simulator.editor.my_files"), true);
    for (const auto& [label, paths, kind] : {std::tuple{"srf-simulator.editor.worlds", &worlds, kWorldFile}, std::tuple{"srf-simulator.editor.objects", &objects, kObjectFile}}) {
      if (paths->empty()) continue;
      auto* folder_item = group(own, QString("%1 (%2)").arg(tr_text(label)).arg(paths->size()), true);
      for (const auto& path : *paths) add(folder_item, path, kind);
      folder_item->setExpanded(true);
    }
    own->setExpanded(true);
  }
  for (const auto& [name, folder] : documents_.packages()) {
    auto* package = group(files_->invisibleRootItem(), qt(name), true);
    package->setToolTip(0, qt(folder));
    for (const auto& [sub, label, kind] : {std::tuple{"worlds", "srf-simulator.editor.worlds", kWorldFile}, std::tuple{"objects", "srf-simulator.editor.objects", kObjectFile}, std::tuple{"robots", "srf-simulator.editor.robots", kObjectFile}}) {
      std::set<std::string> found;
      std::error_code error;
      for (const auto& entry : fs::directory_iterator(fs::path(folder) / sub, error)) {
        const std::string file = entry.path().stem().string();
        if (entry.path().extension() == ".yaml" && !file.ends_with("_robot")) found.insert(entry.path().string());  // *_robot.yaml = 움직이는 방식 (몸이 아니다)
      }
      if (found.empty()) continue;
      auto* folder_item = group(package, QString("%1 (%2)").arg(tr_text(label)).arg(found.size()), kind == kWorldFile);
      for (const auto& path : found) add(folder_item, path, kind);
    }
    package->setExpanded(true);
    if (package->childCount() > 0) package->child(0)->setExpanded(true);
  }
  emit find_->textChanged(find_->text());
}

void MainWindow::mark_modified() {
  for (QTreeWidgetItemIterator it(files_, QTreeWidgetItemIterator::NoChildren); *it != nullptr; ++it) {
    const std::string path = (*it)->data(0, kPath).toString().toStdString();
    if (path.empty()) continue;
    const bool changed = documents_.modified(path);
    QFont font = (*it)->font(0);
    font.setBold(changed || path == world_);
    (*it)->setFont(0, font);
    (*it)->setText(0, (*it)->data(0, kName).toString() + (changed ? "  ● " + tr_text("srf-simulator.editor.modified") : QString()));
    (*it)->setForeground(0, changed ? QBrush(kChanged) : palette().brush(QPalette::Text));
  }
}

void MainWindow::list_things() {
  if (world_.empty()) return;
  Json all;
  try {
    all = documents_.effective(world_);
  } catch (const std::exception&) {
    return;
  }
  QStringList names;
  for (const auto& [name, object] : all["objects"].as_object()) if (!object.is_null()) names << qt(name);
  QStringList now;
  for (int row = 1; row < things_->count(); ++row) now << things_->item(row)->data(kPath).toString();
  if (things_->count() > 0 && names == now) return;
  const QString chosen = things_->currentItem() != nullptr ? things_->currentItem()->data(kPath).toString() : QString();
  things_->blockSignals(true);
  things_->clear();
  things_->addItem(tr_text("srf-simulator.editor.the_world_itself"));
  things_->setCurrentRow(0);
  for (const auto& name : names) {
    auto* item = new QListWidgetItem(name, things_);
    item->setData(kPath, name);
    if (name == chosen) things_->setCurrentItem(item);
  }
  things_->blockSignals(false);
  if (things_->currentRow() == 0 && !chosen.isEmpty()) emit things_->currentItemChanged(things_->currentItem(), nullptr);
}

std::vector<std::string> MainWindow::robots_of(const std::string& object) const {
  std::vector<std::string> out;
  const Json robots = documents_.effective(world_)["robots"];
  for (const auto& [name, robot] : robots.as_object()) if (robot["object"].as_string() == object) out.push_back(name);
  return out;
}

std::string MainWindow::picked() const { return files_->currentItem() != nullptr ? files_->currentItem()->data(0, kPath).toString().toStdString() : std::string(); }

void MainWindow::open_item(QTreeWidgetItem* item) {
  if (item == nullptr) return;
  const std::string path = item->data(0, kPath).toString().toStdString();
  if (item->data(0, kKind).toInt() == kWorldFile) open_world(path);
  else if (item->data(0, kKind).toInt() == kObjectFile) (void)open_object(path);
}

void MainWindow::place(const std::string& object) {
  if (object.empty()) return;
  statusBar()->showMessage(qt(i18n::text("srf-simulator.editor.click_where", stem(object).toStdString())));
  stage_->ask_place([this, object](const render::Vec3& at) {
    statusBar()->showMessage(tr_text("srf-simulator.editor.how_to_edit"));
    try {
      const Json now = documents_.effective(world_)["objects"];
      const std::string kind = fs::path(object).stem().string();
      int n = 1;
      while (now.contains(kind + "_" + std::to_string(n))) ++n;
      Json entry = Json::object(), pose = Json::object();
      entry["extends"] = Json(srf_engine::portable_path(object, world_, documents_.packages()));
      pose["x"] = at.x, pose["y"] = at.y;
      if (at.z > 0.0) pose["z"] = at.z;
      entry["pose"] = pose;
      const Keys to{"objects", kind + "_" + std::to_string(n)};
      // 로봇의 몸이면 움직이는 방식 (<이름>_robot.yaml) 도 같이
      const std::string moves = (fs::path(object).parent_path() / (kind + "_robot.yaml")).string();
      if (fs::exists(moves)) {
        Json robot = Json::object();
        robot["extends"] = Json(srf_engine::portable_path(moves, world_, documents_.packages())), robot["object"] = Json(to[1]);
        documents_.set(world_, {"robots", to[1]}, robot, "place " + to[1]);
      }
      documents_.set(world_, to, entry, "place " + to[1]);
      for (int row = 0; row < things_->count(); ++row) if (things_->item(row)->data(kPath).toString() == qt(to[1])) things_->setCurrentRow(row);
    } catch (const std::exception& error) {
      show_problem(problem_, qt(i18n::local_message(error)));
    }
  });
}

void MainWindow::remember(const std::string& path) {
  for (const auto& [name, folder] : documents_.packages()) {
    const auto inside = fs::path(path).lexically_relative(fs::weakly_canonical(folder));
    if (!inside.empty() && *inside.begin() != "..") return list_files();
  }
  QSettings settings;
  QStringList mine = settings.value("files").toStringList();
  if (!mine.contains(qt(path))) mine << qt(path);
  settings.setValue("files", mine);
  list_files();
  mark_modified();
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
  for (const auto& [name, folder] : documents_.packages()) row(qt(name), qt(folder), name == "srf_simulator");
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
    Packages next{{"srf_simulator", documents_.packages().at("srf_simulator")}};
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

void MainWindow::show_title() {
  setWindowTitle(QString("%1%2 — %3").arg(stem(world_), documents_.modified(world_) ? "  ● " + tr_text("srf-simulator.editor.modified") : QString(), qApp->applicationDisplayName()));
}

void MainWindow::keyPressEvent(QKeyEvent* event) {
  if (event->key() == Qt::Key_Escape) {
    stage_->ask_place({});
    statusBar()->showMessage(tr_text("srf-simulator.editor.how_to_edit"));
    return;
  }
  QMainWindow::keyPressEvent(event);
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
