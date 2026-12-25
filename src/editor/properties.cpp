#include "properties.hpp"

#include <QColorDialog>
#include <QComboBox>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QMenu>
#include <QPainter>
#include <QStyledItemDelegate>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>

#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/yaml.hpp"

namespace srf_simulator::editor {

namespace i18n = srf_engine::i18n;
using srf_engine::Json;

namespace {
constexpr int kAt = Qt::UserRole, kText = Qt::UserRole + 1, kFilled = Qt::UserRole + 2;

QStringList list_of(const Keys& keys) {
  QStringList out;
  for (const auto& key : keys) out << QString::fromStdString(key);
  return out;
}
Keys keys_of(const QTreeWidgetItem* item) {
  Keys out;
  for (const auto& key : item->data(0, kAt).toStringList()) out.push_back(key.toStdString());
  return out;
}

// 한 줄로: 0.4 · [0.4, 0.4, 0.04] · 글
std::string line_of(const Json& value) {
  if (value.is_string()) return value.as_string();
  if (!value.is_array()) return value.dump();
  std::string out = "[";
  for (const auto& one : value.as_array()) {
    if (out.size() > 1) out += ", ";
    if (one.is_object()) {
      out += "{";
      for (const auto& [key, inner] : one.as_object()) out += (out.back() == '{' ? "" : ", ") + key + ": " + line_of(inner);
      out += "}";
    } else {
      out += line_of(one);
    }
  }
  return out + "]";
}

// 고르는 칸은 고르기 상자로, 나머지는 글로
class Cells : public QStyledItemDelegate {
 public:
  using QStyledItemDelegate::QStyledItemDelegate;
  QWidget* createEditor(QWidget* parent, const QStyleOptionViewItem& option, const QModelIndex& index) const override {
    if (index.column() != 1) return nullptr;
    const QStringList at = index.siblingAtColumn(0).data(kAt).toStringList();
    Keys above;
    for (int i = 0; i + 1 < at.size(); ++i) above.push_back(at[i].toStdString());
    const auto choices = choices_of(at.back().toStdString(), above);
    if (choices.empty()) return QStyledItemDelegate::createEditor(parent, option, index);
    auto* box = new QComboBox(parent);
    for (const auto& choice : choices) box->addItem(QString::fromStdString(choice));
    QObject::connect(box, &QComboBox::activated, box, [this, box] { auto* self = const_cast<Cells*>(this); emit self->commitData(box); emit self->closeEditor(box); });
    QTimer::singleShot(0, box, &QComboBox::showPopup);
    return box;
  }
  void setEditorData(QWidget* editor, const QModelIndex& index) const override {
    if (auto* box = qobject_cast<QComboBox*>(editor)) box->setCurrentText(index.data().toString());
    else QStyledItemDelegate::setEditorData(editor, index);
  }
  void setModelData(QWidget* editor, QAbstractItemModel* model, const QModelIndex& index) const override {
    if (auto* box = qobject_cast<QComboBox*>(editor)) model->setData(index, box->currentText());
    else QStyledItemDelegate::setModelData(editor, model, index);
  }
};

QIcon swatch(const Json& color) {
  QPixmap picture(28, 14);
  const auto part = [&](std::size_t i) { return static_cast<int>(std::clamp(color.as_array()[i].as_double(), 0.0, 1.0) * 255.0); };
  picture.fill(QColor(part(0), part(1), part(2)));
  return picture;
}
bool is_color(const std::string& name, const Json& value) {
  return (name == "color" || name == "sky" || name == "background" || name == "ground") && value.is_array() && value.as_array().size() == 3;
}
}  // namespace

Properties::Properties(Documents& documents, Whole whole, QWidget* parent) : QWidget(parent), documents_(documents), whole_(whole) {
  tree_ = new QTreeWidget;
  tree_->setColumnCount(2);
  tree_->setHeaderLabels({i18n::tr("srf-simulator.editor.field"), i18n::tr("srf-simulator.editor.value")});
  tree_->header()->setSectionResizeMode(0, QHeaderView::Interactive);
  tree_->header()->resizeSection(0, 250);
  tree_->setAlternatingRowColors(true);
  tree_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  tree_->setItemDelegate(new Cells(tree_));
  add_ = new QToolButton;
  add_->setText(i18n::tr("srf-simulator.editor.add"));
  add_->setPopupMode(QToolButton::InstantPopup);
  add_->setMenu(new QMenu(add_));
  remove_ = new QToolButton;
  remove_->setText(i18n::tr("srf-simulator.editor.remove"));
  auto* buttons = new QHBoxLayout;
  buttons->addWidget(add_), buttons->addWidget(remove_), buttons->addStretch();
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(0, 0, 0, 0);
  column->addWidget(tree_), column->addLayout(buttons);

  connect(add_->menu(), &QMenu::aboutToShow, this, &Properties::add_menu);
  connect(remove_, &QToolButton::clicked, this, &Properties::remove);
  connect(tree_, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* item, int column) { if (column == 1) edit(item); });
  connect(tree_, &QTreeWidget::itemActivated, this, [this](QTreeWidgetItem* item, int) { edit(item); });
  connect(tree_, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* item, int column) { if (!filling_ && column == 1) accept(item); });
  connect(tree_, &QTreeWidget::itemExpanded, this, [this](QTreeWidgetItem* item) {
    const Keys at = keys_of(item);
    open_.insert(at);
    if (item->data(0, kFilled).toBool()) return;
    filling_ = true;
    qDeleteAll(item->takeChildren());
    fill(item, Documents::at(documents_.effective(path_), at), at);
    filling_ = false;
  });
  connect(tree_, &QTreeWidget::itemCollapsed, this, [this](QTreeWidgetItem* item) { if (!filling_) open_.erase(keys_of(item)); });
  connect(tree_, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem* item) { if (!filling_ && item != nullptr) emit selected(keys_of(item)); });
  connect(&documents_, &Documents::changed, this, [this] { refresh(); });
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });
}

void Properties::show_document(const std::string& path, Keys root, std::set<std::string> hidden) {
  if (path == path_ && root == root_) return;
  path_ = path, root_ = std::move(root), hidden_ = std::move(hidden);
  open_.clear();
  Keys pose = root_;
  pose.push_back("pose");
  open_.insert(pose);
  refresh();
}

Keys Properties::current() const { return tree_->currentItem() != nullptr ? keys_of(tree_->currentItem()) : root_; }

void Properties::refresh() {
  if (path_.empty()) return;
  Json all;
  try {
    all = documents_.effective(path_);
  } catch (const std::exception&) {
    return;  // 읽히지 않는 글: 화면이 까닭을 말한다. 마지막 모습을 둔다
  }
  const Keys now = current();
  filling_ = true;
  tree_->clear();
  fill(tree_->invisibleRootItem(), Documents::at(all, root_), root_);
  filling_ = false;
  select(now);
}

void Properties::fill(QTreeWidgetItem* parent, const Json& value, const Keys& at) {
  parent->setData(0, kFilled, true);
  const Json written = Documents::at(documents_.written(path_), at);
  const bool named = !at.empty() && names_things(at.back());
  // 아는 칸은 정한 차례로, 나머지는 적힌 차례로
  std::vector<std::pair<std::string, Json>> rows;
  for (const auto& [key, one] : value.as_object()) if (!one.is_null() && (at != root_ || hidden_.count(key) == 0)) rows.emplace_back(key, one);
  if (!named) {
    const auto& order = fields_of(at, whole_);
    const auto place = [&](const std::string& key) { return std::find_if(order.begin(), order.end(), [&](const Field& field) { return key == field.name; }) - order.begin(); };
    std::stable_sort(rows.begin(), rows.end(), [&](const auto& a, const auto& b) { return place(a.first) < place(b.first); });
  }
  for (const auto& [key, one] : rows) {
    Keys here = at;
    here.push_back(key);
    auto* item = new QTreeWidgetItem(parent);
    const char* label = named ? "" : label_of(key);
    item->setText(0, *label == '\0' ? QString::fromStdString(key) : QString("%1  (%2)").arg(i18n::tr(label), QString::fromStdString(key)));
    item->setData(0, kAt, list_of(here));
    const bool own = written.contains(key);
    for (int column : {0, 1}) {
      QFont font = item->font(column);
      font.setBold(own);
      item->setFont(column, font);
      if (!own) item->setForeground(column, palette().brush(QPalette::Disabled, QPalette::Text));
    }
    if (one.is_object()) {
      item->setData(0, kFilled, false);
      item->setText(1, i18n::text("srf-simulator.editor.items", one.as_object().size()).c_str());
      new QTreeWidgetItem(item);  // 펼 때 채운다
      if (open_.count(here) > 0) {
        qDeleteAll(item->takeChildren());
        fill(item, one, here);
        item->setExpanded(true);
      }
      continue;
    }
    if (one.is_bool()) {
      item->setCheckState(1, one.as_bool() ? Qt::Checked : Qt::Unchecked);
      item->setData(1, kText, one.as_bool() ? "true" : "false");
      continue;
    }
    const QString text = QString::fromStdString(line_of(one));
    item->setText(1, text), item->setData(1, kText, text), item->setToolTip(1, text);
    item->setFlags(item->flags() | Qt::ItemIsEditable);
    if (is_color(key, one)) item->setIcon(1, swatch(one));
  }
}

void Properties::select(const Keys& at) {
  if (at.size() < root_.size() || !std::equal(root_.begin(), root_.end(), at.begin())) return;
  filling_ = true;
  QTreeWidgetItem* item = tree_->invisibleRootItem();
  for (std::size_t i = root_.size(); i < at.size(); ++i) {
    const Keys here(at.begin(), at.begin() + static_cast<std::ptrdiff_t>(i) + 1);
    QTreeWidgetItem* found = nullptr;
    for (int row = 0; row < item->childCount(); ++row) if (keys_of(item->child(row)) == here) found = item->child(row);
    if (found == nullptr) break;
    item = found;
    if (item->childCount() > 0 && (i + 1 < at.size() || (i > 0 && names_things(at[i - 1])))) {
      if (!item->data(0, kFilled).toBool()) {
        qDeleteAll(item->takeChildren());
        fill(item, Documents::at(documents_.effective(path_), here), here);
      }
      open_.insert(here);
      item->setExpanded(true);
    }
  }
  tree_->setCurrentItem(item == tree_->invisibleRootItem() ? nullptr : item);
  if (item != tree_->invisibleRootItem()) tree_->scrollToItem(item);
  filling_ = false;
}

void Properties::change(const std::function<void()>& what) {
  try {
    what();
  } catch (const std::exception& error) {
    emit failed(QString::fromStdString(i18n::local_message(error)));
    QTimer::singleShot(0, this, &Properties::refresh);
  }
}

void Properties::edit(QTreeWidgetItem* item) {
  const Keys at = keys_of(item);
  if (at.empty()) return;
  const std::string& name = at.back();
  const Json value = Documents::at(documents_.effective(path_), at);
  if (is_color(name, value)) {
    const auto part = [&](std::size_t i) { return static_cast<float>(std::clamp(value.as_array()[i].as_double(), 0.0, 1.0)); };
    const QColor chosen = QColorDialog::getColor(QColor::fromRgbF(part(0), part(1), part(2)), this, QString::fromStdString(name));
    if (!chosen.isValid()) return;
    Json color = Json::array();
    for (const float one : {chosen.redF(), chosen.greenF(), chosen.blueF()}) color.push(std::round(static_cast<double>(one) * 1000.0) / 1000.0);
    change([&] { documents_.set(path_, at, color); });
  } else if (takes_file(name)) {
    if (const std::string file = pick_file(name, value.as_string()); !file.empty()) change([&] { documents_.set(path_, at, Json(file)); });
  } else if ((item->flags() & Qt::ItemIsEditable) != 0) {
    tree_->editItem(item, 1);
  }
}

std::string Properties::pick_file(const std::string& field, const std::string& now) {
  namespace fs = std::filesystem;
  const fs::path data = documents_.packages().at("srf_simulator");
  std::string start = (field == "texture" ? data / "textures" : field == "mesh" ? data / "objects" / "meshes" : data / "robots").string();
  if (!now.empty()) {
    const auto old = srf_engine::yaml::resolve_path(now, path_, documents_.packages());
    if (fs::exists(old)) start = old;
  }
  const QString filter = field == "texture" ? "*.png *.jpg *.jpeg" : field == "mesh" ? "*.obj *.stl" : "*.urdf";
  const QString file = QFileDialog::getOpenFileName(this, QString::fromStdString(field), QString::fromStdString(start), filter);
  return file.isEmpty() ? std::string() : srf_engine::portable_path(file.toStdString(), path_, documents_.packages());
}

void Properties::accept(QTreeWidgetItem* item) {
  const Keys at = keys_of(item);
  const std::string old = item->data(1, kText).toString().toStdString();
  const bool check = item->data(1, Qt::CheckStateRole).isValid();  // 예 · 아니오 칸
  const std::string text = check ? (item->checkState(1) == Qt::Checked ? "true" : "false") : item->text(1).trimmed().toStdString();
  if (text == old || text.empty()) {
    if (text != old) QTimer::singleShot(0, this, &Properties::refresh);
    return;
  }
  // 문서가 바뀌면 나무를 새로 채운다: 이 항목이 없어지기 전에 부른 쪽 (Qt) 이 끝나게 한다
  QTimer::singleShot(0, this, [this, at, text] {
    change([&] {
      if (at.back() == "shape") return set_shape(Keys(at.begin(), at.end() - 1), text);
      const Json was = Documents::at(documents_.effective(path_), at);
      const Json value = was.is_string() && !srf_engine::yaml::parse("v: " + text)["v"].is_number() ? Json(text) : srf_engine::yaml::parse("v: " + text)["v"];
      if (was.is_number() && !value.is_number() && at.back() != "seed") throw i18n::Error("srf-simulator.editor.takes_a_number", at.back().c_str());
      documents_.set(path_, at, value);
    });
  });
}

void Properties::set_shape(const Keys& part, const std::string& shape) {
  const Json now = Documents::at(documents_.effective(path_), part);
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
  std::string tag = "shape " + shape;
  for (const auto& key : part) tag += "." + key;  // 되돌리기는 한 번에
  const auto in = [&part](const std::string& key) {
    Keys out = part;
    out.push_back(key);
    return out;
  };
  for (const char* key : {"size", "radius", "height", "mesh", "scale", "collides"})
    if (now.contains(key) && !now[key].is_null() && (std::string(key) != "collides" || shape == "mesh")) documents_.remove(path_, in(key), tag);
  for (const auto& [key, value] : needs) documents_.set(path_, in(key), value, tag);
}

void Properties::add_menu() {
  QMenu* menu = add_->menu();
  menu->clear();
  Keys at = current();
  const Json all = documents_.effective(path_);
  while (at.size() > root_.size() && !Documents::at(all, at).is_object()) at.pop_back();  // 값을 골랐으면 그 값이 든 맵에
  const auto put = [this](const Keys& where, const std::string& name, const std::string& yaml) {
    Keys to = where;
    to.push_back(name);
    change([&] {
      documents_.set(path_, to, srf_engine::yaml::parse("v: " + yaml)["v"]);
      select(to);
      emit selected(to);
    });
  };
  // 부품: 어디서든 가까운 parts 에
  Keys object = at;
  while (object.size() > root_.size() && (object.back() == "pose" || object.back() == "parts" || (object.size() > 1 && object[object.size() - 2] == "parts"))) object.pop_back();
  const Json holder = Documents::at(all, object);
  if (whole_ == Whole::Object && (object.empty() || names_things(object.size() > 1 ? object[object.size() - 2] : ""))) {
    const auto free = [&holder](const std::string& kind) {
      int n = 1;
      while (holder["parts"].contains(kind + "_" + std::to_string(n))) ++n;
      return kind + "_" + std::to_string(n);
    };
    Keys parts = object;
    parts.push_back("parts");
    const std::pair<const char*, std::pair<const char*, const char*>> shapes[] = {
        {"box", {i18n::tr("srf-simulator.editor.part_box"), "{shape: box, size: [0.1, 0.1, 0.1]}"}},
        {"cylinder", {i18n::tr("srf-simulator.editor.part_cylinder"), "{shape: cylinder, radius: 0.05, height: 0.1}"}},
        {"sphere", {i18n::tr("srf-simulator.editor.part_sphere"), "{shape: sphere, radius: 0.05}"}},
        {"capsule", {i18n::tr("srf-simulator.editor.part_capsule"), "{shape: capsule, radius: 0.03, height: 0.15}"}}};
    for (const auto& [kind, what] : shapes)
      menu->addAction(what.first, this, [put, parts, name = free(kind), yaml = std::string(what.second)] { put(parts, name, yaml); });
    menu->addAction(i18n::tr("srf-simulator.editor.part_mesh"), this, [this, put, parts, name = free("mesh")] {
      if (const std::string file = pick_file("mesh", {}); !file.empty()) put(parts, name, "{shape: mesh, mesh: \"" + file + "\"}");
    });
    menu->addSeparator();
  }
  // 고른 맵의 칸, 그리고 그 맵이 든 부품 · 물건의 칸 (자리를 골랐어도 색을 더할 수 있게)
  for (;; at.pop_back()) {
    const Json now = Documents::at(all, at);
    for (const Field& field : fields_of(at, whole_)) {
      if (now.contains(field.name) && !now[field.name].is_null()) continue;
      menu->addAction(QString("%1  (%2)").arg(i18n::tr(field.label), field.name), this, [this, put, at, field] {
        std::string yaml = field.usual;
        if (takes_file(field.name)) {
          yaml = pick_file(field.name, {});
          if (yaml.empty()) return;
          yaml = "\"" + yaml + "\"";
        }
        put(at, field.name, yaml);
      });
    }
    if (at.size() <= root_.size() || (at.size() > 1 && names_things(at[at.size() - 2]))) break;
    menu->addSeparator();
  }
  if (menu->isEmpty()) menu->addAction(i18n::tr("srf-simulator.editor.nothing_to_add"))->setEnabled(false);
}

void Properties::remove() {
  const Keys at = current();
  if (at.size() <= root_.size()) return;
  change([&] { documents_.remove(path_, at); });
}

}  // namespace srf_simulator::editor
