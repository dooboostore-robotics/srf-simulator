#include "library.hpp"

#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QDragEnterEvent>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLineEdit>
#include <QListWidget>
#include <QImageReader>
#include <QMimeData>
#include <QPointer>
#include <QSettings>
#include <QStandardPaths>
#include <QVBoxLayout>

#include <filesystem>
#include <set>
#include <tuple>

#include "drawing.hpp"
#include "srf_engine/util/i18n.hpp"
#include "stage.hpp"

namespace srf_simulator::editor {

namespace fs = std::filesystem;
namespace i18n = srf_engine::i18n;
using srf_engine::Json;

namespace {
constexpr int kPath = Qt::UserRole, kWorld = Qt::UserRole + 1;
constexpr int kWide = 112, kHigh = 84;

QString qt(const std::string& text) { return QString::fromStdString(text); }
QString stem(const std::string& path) { return QFileInfo(qt(path)).completeBaseName(); }

QStringList pictures_in(const QMimeData* mime) {
  QStringList out;
  for (const auto& url : mime->urls()) if (const QString file = url.toLocalFile(); is_picture(file.toStdString())) out << file;
  return out;
}

class Items : public QListWidget {
 public:
  Items() {
    setViewMode(QListView::IconMode);
    setIconSize({kWide, kHigh});
    setGridSize({kWide + 16, kHigh + 30});
    setResizeMode(QListView::Adjust);
    setMovement(QListView::Static);
    setUniformItemSizes(true);
    setDragEnabled(true);
    setDragDropMode(QAbstractItemView::DragOnly);
    setTextElideMode(Qt::ElideMiddle);
    setWordWrap(false);
    setContextMenuPolicy(Qt::CustomContextMenu);
    setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
  }
  QStringList mimeTypes() const override { return {kFileMime}; }
  QMimeData* mimeData(const QList<QListWidgetItem*>& items) const override {
    auto* out = new QMimeData;
    if (!items.isEmpty()) out->setData(kFileMime, items.front()->data(kPath).toString().toUtf8());
    return out;
  }
  Qt::DropActions supportedDropActions() const override { return Qt::CopyAction; }
};
}  // namespace

Library::Library(Documents& documents, QWidget* parent) : QWidget(parent), documents_(documents) {
  setAcceptDrops(true);
  pool_.setMaxThreadCount(3);  // 3D 화면이 쓸 몫을 남긴다
  find_ = new QLineEdit;
  find_->setPlaceholderText(i18n::tr("srf-simulator.editor.find_in_all"));
  find_->setClearButtonEnabled(true);
  names_ = new QListWidget;
  names_->setObjectName("groups");
  items_ = new Items;
  auto* left = new QWidget;
  left->setFixedWidth(210);
  auto* rows = new QVBoxLayout(left);
  rows->setContentsMargins(0, 0, 0, 0), rows->setSpacing(6);
  rows->addWidget(find_), rows->addWidget(names_);
  auto* line = new QHBoxLayout(this);
  line->setContentsMargins(6, 6, 6, 6), line->setSpacing(6);
  line->addWidget(left), line->addWidget(items_, 1);

  connect(names_, &QListWidget::currentRowChanged, this, [this] {
    const QSignalBlocker quiet(find_);
    find_->clear();
    show_items();
  });
  connect(find_, &QLineEdit::textChanged, this, &Library::show_items);
  connect(items_, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* item) { emit activated(item->data(kPath).toString(), item->data(kWorld).toBool()); });
  connect(items_, &QListWidget::customContextMenuRequested, this, [this](const QPoint& at) {
    if (auto* item = items_->itemAt(at)) emit menu_wanted(item->data(kPath).toString(), item->data(kWorld).toBool(), items_->viewport()->mapToGlobal(at));
  });
  connect(&documents_, &Documents::changed, this, [this](const QString& path) {
    if (path.isEmpty()) read_groups();
    mark();
  });
  read_groups();
  for (int row = 0; row < static_cast<int>(groups_.size()); ++row) if (!groups_[static_cast<std::size_t>(row)].world) {
    names_->setCurrentRow(row);
    break;
  }
}

Library::~Library() {
  pool_.clear();
  pool_.waitForDone();
}

void Library::read_groups() {
  const int now = names_->currentRow();
  const QString chosen = now >= 0 ? groups_[static_cast<std::size_t>(now)].name : QString();
  groups_.clear();
  Group worlds{i18n::tr("srf-simulator.editor.my_worlds"), true, {}}, objects{i18n::tr("srf-simulator.editor.my_objects"), false, {}}, pictures{i18n::tr("srf-simulator.editor.my_textures"), false, {}};
  for (const auto& path : QSettings().value("files").toStringList()) {
    if (!fs::exists(path.toStdString())) continue;
    if (is_picture(path.toStdString())) {
      pictures.files.push_back(path.toStdString());
      continue;
    }
    bool world = true;  // 지금은 읽히지 않는 글: 월드로 열어 까닭을 보게 둔다
    try {
      world = is_world(documents_, path.toStdString());
    } catch (const std::exception&) {
    }
    (world ? worlds : objects).files.push_back(path.toStdString());
  }
  if (!objects.files.empty()) groups_.push_back(objects);
  if (!worlds.files.empty()) groups_.push_back(worlds);
  if (!pictures.files.empty()) groups_.push_back(pictures);
  for (const auto& [name, folder] : documents_.packages()) {
    for (const auto& [sub, label, world] : {std::tuple{"objects", "srf-simulator.editor.objects", false}, std::tuple{"robots", "srf-simulator.editor.robots", false}, std::tuple{"worlds", "srf-simulator.editor.worlds", true}, std::tuple{"textures", "srf-simulator.editor.textures", false}}) {
      std::set<std::string> found;
      std::error_code error;
      for (const auto& entry : fs::directory_iterator(fs::path(folder) / sub, error))
        if (std::string(sub) == "textures" ? is_picture(entry.path().string()) && !is_companion(entry.path().string()) : entry.path().extension() == ".yaml" && !entry.path().stem().string().ends_with("_robot")) found.insert(fs::weakly_canonical(entry.path()).string());  // *_robot.yaml = 움직이는 방식 (몸이 아니다)
      if (found.empty()) continue;
      const QString title = i18n::tr(label);
      groups_.push_back({documents_.packages().size() > 1 ? title + "  ·  " + qt(name) : title, world, {found.begin(), found.end()}});
    }
  }
  const QSignalBlocker quiet(names_);
  names_->clear();
  for (const auto& group : groups_) names_->addItem(QString("%1  %2").arg(group.name).arg(group.files.size()));
  for (std::size_t i = 0; i < groups_.size(); ++i) if (groups_[i].name == chosen) names_->setCurrentRow(static_cast<int>(i));
  show_items();
}

void Library::show_items() {
  items_->clear();
  pool_.clear();  // 이제 안 보이는 그림은 그리지 않는다
  const QString words = find_->text().trimmed();
  std::set<std::string> shown;
  for (std::size_t i = 0; i < groups_.size(); ++i) {
    if (words.isEmpty() && static_cast<int>(i) != names_->currentRow()) continue;
    for (const auto& path : groups_[i].files) {
      if ((!words.isEmpty() && !stem(path).contains(words, Qt::CaseInsensitive)) || !shown.insert(path).second) continue;
      auto* item = new QListWidgetItem(stem(path), items_);
      item->setData(kPath, qt(path)), item->setData(kWorld, groups_[i].world);
      item->setToolTip(qt(path));
      want_picture(item, path, groups_[i].world);
    }
  }
  mark();
}

void Library::want_picture(QListWidgetItem* item, const std::string& path, bool world) {
  const QFileInfo file(qt(path));
  const QString key = QCryptographicHash::hash((file.filePath() + "|" + QString::number(file.lastModified().toMSecsSinceEpoch()) + "|2").toUtf8(), QCryptographicHash::Sha1).toHex();
  if (const auto found = pictures_.find(key.toStdString()); found != pictures_.end()) return item->setIcon(found->second);
  static const QIcon empty = [] {
    QPixmap blank(kWide, kHigh);
    blank.fill(QColor(51, 54, 59));
    return QIcon(blank);
  }();
  item->setIcon(empty);
  const QString folder = QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + "/pictures", saved = folder + "/" + key + ".png";
  pool_.start([this, path, world, key, folder, saved, packages = documents_.packages()] {
    QImage image(saved);
    if (image.isNull()) {
      try {
        if (is_picture(path)) {
          QImageReader reader(qt(path));
          image = reader.read().scaled(kWide * 2, kHigh * 2, Qt::KeepAspectRatio, Qt::SmoothTransformation);
          if (image.isNull()) return;
        } else {
          image = picture_of(path, world, packages, kWide * 2, kHigh * 2);
        }
        QDir().mkpath(folder);
        image.save(saved);
      } catch (const std::exception&) {  // 틀린 파일: 빈 그림으로 둔다. 까닭은 열 때 보인다
        return;
      }
    }
    // ~Library 가 pool_ 을 기다리므로 this 는 살아 있다
    QMetaObject::invokeMethod(this, [this, path, key, image] {
      QPixmap pixmap = QPixmap::fromImage(image);
      pixmap.setDevicePixelRatio(2.0);
      const QIcon icon = pictures_[key.toStdString()] = QIcon(pixmap);
      for (int row = 0; row < items_->count(); ++row) if (items_->item(row)->data(kPath).toString() == qt(path)) items_->item(row)->setIcon(icon);
    }, Qt::QueuedConnection);
  });
}

void Library::mark() {
  for (int row = 0; row < items_->count(); ++row) {
    auto* item = items_->item(row);
    const std::string path = item->data(kPath).toString().toStdString();
    const bool changed = documents_.modified(path);
    item->setText((changed ? "● " : "") + stem(path));
    item->setToolTip(changed ? qt(path) + "\n" + i18n::tr("srf-simulator.editor.modified") : qt(path));
    item->setForeground(changed ? QBrush(QColor(255, 170, 70)) : QBrush());
    QFont font = item->font();
    font.setBold(path == open_);
    item->setFont(font);
  }
}

void Library::set_open(const std::string& world) {
  open_ = world;
  mark();
}

void Library::dragEnterEvent(QDragEnterEvent* event) {
  if (!pictures_in(event->mimeData()).isEmpty()) event->acceptProposedAction();
}

void Library::dropEvent(QDropEvent* event) {
  event->acceptProposedAction();
  emit pictures_dropped(pictures_in(event->mimeData()));
}

bool Library::mine(const std::string& path) { return QSettings().value("files").toStringList().contains(qt(path)); }

void Library::forget(const std::string& path) {
  QSettings settings;
  QStringList mine = settings.value("files").toStringList();
  mine.removeAll(qt(path));
  settings.setValue("files", mine);
  read_groups();
}

void Library::remember(const std::string& path) {
  for (const auto& [name, folder] : documents_.packages()) {
    const auto inside = fs::path(path).lexically_relative(fs::weakly_canonical(folder));
    if (!inside.empty() && *inside.begin() != "..") return read_groups();
  }
  QSettings settings;
  QStringList mine = settings.value("files").toStringList();
  mine.removeAll(qt(path));
  mine.prepend(qt(path));
  settings.setValue("files", mine);
  read_groups();
}

void Library::show_file(const std::string& path) {
  remember(path);
  for (std::size_t i = 0; i < groups_.size(); ++i) {
    if (std::find(groups_[i].files.begin(), groups_[i].files.end(), path) == groups_[i].files.end()) continue;
    const QSignalBlocker quiet(find_);
    find_->clear();
    names_->setCurrentRow(static_cast<int>(i));
    show_items();
    break;
  }
  for (int row = 0; row < items_->count(); ++row) {
    if (items_->item(row)->data(kPath).toString() != qt(path)) continue;
    items_->setCurrentRow(row);
    items_->scrollToItem(items_->item(row));
  }
}

}  // namespace srf_simulator::editor
