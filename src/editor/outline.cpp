#include "outline.hpp"

#include <QFileInfo>
#include <QLineEdit>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QVBoxLayout>

#include <functional>

#include "srf_engine/util/i18n.hpp"

namespace srf_simulator::editor {

namespace i18n = srf_engine::i18n;
using srf_engine::Json;

namespace {
constexpr int kAt = Qt::UserRole;

QVariant pack(const Keys& at) {
  QStringList out;
  for (const auto& key : at) out << QString::fromStdString(key);
  return out;
}
Keys keys_of(const QTreeWidgetItem* item) {
  Keys out;
  for (const auto& key : item->data(0, kAt).toStringList()) out.push_back(key.toStdString());
  return out;
}

// 이름을 붙인 것들을 차례로 (월드에서는 놓인 물건까지만)
void walk(const Json& node, const Keys& at, bool deep, const std::function<void(const Keys&, const Json&)>& each) {
  for (const char* kind : {"objects", "parts", "lights", "one_of"}) {
    if (!deep && std::string(kind) != "objects") continue;
    for (const auto& [name, one] : node[kind].as_object()) {
      if (one.is_null()) continue;
      Keys here = at;
      here.insert(here.end(), {kind, name});
      each(here, one);
      if (deep) walk(one, here, deep, each);
    }
  }
}
}  // namespace

Outline::Outline(Documents& documents, Whole whole, QWidget* parent) : QWidget(parent), documents_(documents), whole_(whole) {
  find_ = new QLineEdit;
  find_->setPlaceholderText(i18n::tr("srf-simulator.editor.find"));
  find_->setClearButtonEnabled(true);
  tree_ = new QTreeWidget;
  tree_->setHeaderHidden(true);
  tree_->setIndentation(14);
  tree_->setContextMenuPolicy(Qt::CustomContextMenu);
  tree_->setEditTriggers(QAbstractItemView::EditKeyPressed);
  tree_->setExpandsOnDoubleClick(false);
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(6, 6, 6, 6), column->setSpacing(6);
  column->addWidget(find_), column->addWidget(tree_);

  connect(find_, &QLineEdit::textChanged, this, [this](const QString& words) {
    for (QTreeWidgetItemIterator it(tree_); *it != nullptr; ++it) (*it)->setHidden(!words.isEmpty());
    if (words.isEmpty()) return;
    for (QTreeWidgetItemIterator it(tree_); *it != nullptr; ++it)
      if ((*it)->text(0).contains(words, Qt::CaseInsensitive)) for (auto* item = *it; item != nullptr; item = item->parent()) item->setHidden(false);
  });
  connect(tree_, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem* item) {
    if (filling_ || item == nullptr) return;
    selected_ = keys_of(item);
    emit selected(selected_);
  });
  connect(tree_, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* item) { emit activated(keys_of(item)); });
  connect(tree_, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* item) {
    if (filling_) return;
    const Keys at = keys_of(item);
    const QString name = item->text(0).trimmed();
    QMetaObject::invokeMethod(this, [this, at, name] {
      shown_.reset();
      if (name.isEmpty() || name.toStdString() == at.back()) refresh();  // 그대로 둔다
      else emit renamed(at, name);
    }, Qt::QueuedConnection);
  });
  connect(tree_, &QTreeWidget::customContextMenuRequested, this, [this](const QPoint& at) {
    if (auto* item = tree_->itemAt(at)) emit menu_wanted(keys_of(item), tree_->viewport()->mapToGlobal(at));
  });
  connect(&documents_, &Documents::changed, this, &Outline::refresh);
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });
}

void Outline::show_document(const std::string& path) {
  path_ = path;
  shown_.reset();
  selected_.clear();
  find_->clear();
  refresh();
}

void Outline::refresh() {
  if (path_.empty()) return;
  Json all;
  try {
    all = documents_.effective(path_);
  } catch (const std::exception&) {
    return;  // 읽히지 않는 글: 화면이 까닭을 말한다. 마지막 모습을 둔다
  }
  const QString name = QFileInfo(QString::fromStdString(path_)).completeBaseName();
  std::vector<Keys> rows;
  walk(all, {}, whole_ == Whole::Object, [&](const Keys& at, const Json&) { rows.push_back(at); });
  filling_ = true;
  if (rows != shown_) {
    std::set<Keys> closed;
    for (QTreeWidgetItemIterator it(tree_); *it != nullptr; ++it) if ((*it)->childCount() > 0 && !(*it)->isExpanded()) closed.insert(keys_of(*it));
    const bool first = !shown_;
    shown_ = rows;
    tree_->clear();
    std::map<Keys, QTreeWidgetItem*> items;
    auto* top = items[{}] = new QTreeWidgetItem(tree_, {name});
    top->setData(0, kAt, QStringList());
    walk(all, {}, whole_ == Whole::Object, [&](const Keys& at, const Json& one) {
      auto* item = items[at] = new QTreeWidgetItem(items.at(Keys(at.begin(), at.end() - 2)), {QString::fromStdString(at.back())});
      item->setData(0, kAt, pack(at));
      item->setFlags(item->flags() | Qt::ItemIsEditable);
      const std::string& kind = at[at.size() - 2];
      const char* what = kind == "parts" ? i18n::tr("srf-simulator.editor.a_part") : kind == "one_of" ? i18n::tr("srf-simulator.editor.a_shape") : kind == "lights" ? i18n::tr("srf-simulator.editor.a_light") : i18n::tr("srf-simulator.editor.an_object");
      item->setToolTip(0, one["shape"].is_string() ? QString("%1 (%2)").arg(what, QString::fromStdString(one["shape"].as_string())) : QString(what));
      if (kind == "one_of") item->setForeground(0, QColor(150, 170, 200));
    });
    for (auto& [at, item] : items) item->setExpanded(first ? at.empty() || at[at.size() - 2] != "one_of" : closed.count(at) == 0);
    emit find_->textChanged(find_->text());
  }
  tree_->topLevelItem(0)->setText(0, name);
  filling_ = false;
  select(selected_);
}

QTreeWidgetItem* Outline::item_at(const Keys& at) const {
  for (QTreeWidgetItemIterator it(tree_); *it != nullptr; ++it) if (keys_of(*it) == at) return *it;
  return nullptr;
}

void Outline::select(const Keys& at) {
  selected_ = at;
  auto* item = item_at(at);
  if (item == tree_->currentItem()) return;
  filling_ = true;
  tree_->setCurrentItem(item);
  if (item != nullptr) tree_->scrollToItem(item);
  filling_ = false;
}

void Outline::rename(const Keys& at) {
  if (auto* item = item_at(at); item != nullptr && !at.empty()) tree_->editItem(item, 0);
}

}  // namespace srf_simulator::editor
