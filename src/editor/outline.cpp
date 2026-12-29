#include "outline.hpp"

#include <QDropEvent>
#include <QFileInfo>
#include <QHeaderView>
#include <QLineEdit>
#include <QPainter>
#include <QPainterPath>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QVBoxLayout>

#include <cmath>
#include <functional>

#include "bones.hpp"
#include "connect.hpp"
#include "srf_engine/util/i18n/text.hpp"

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

// 이름을 붙인 것들을 차례로 (월드에서는 놓인 물건까지만). 부품 · 등은 shape 의 모양의 것이고, 그 모양이 뺀 것은 null 로 준다
void walk(const Json& node, const Keys& at, bool deep, std::uint32_t shape, const std::function<void(const Keys&, const Json&)>& each) {
  const auto list = [&](const Json& in, const Keys& where, const char* kind, bool lost) {
    for (const auto& [name, one] : in[kind].as_object()) {
      if (one.is_null() && !lost) continue;
      Keys here = where;
      here.insert(here.end(), {kind, name});
      each(here, one);
      if (deep && !one.is_null()) walk(one, here, deep, shape, each);
    }
  };
  Keys where = at;
  Json own = node;
  if (const std::string name = Documents::shape_of(node, shape); !name.empty()) {
    where.insert(where.end(), {"one_of", name});
    own = Documents::seen(node, {"one_of", name});
  }
  if (!deep) return list(own, where, "robots", false), list(own, where, "objects", where != at);  // 월드의 배치는 물건을 바꾼다. 로봇은 어느 배치에나 있다
  for (const char* kind : {"objects", "parts", "lights"}) list(own, where, kind, where != at);
}
// 나무에서의 자리: 모양은 줄이 따로 없다 (탭이다)
Keys row_of(Keys at) {
  if (at.size() > 1 && at[at.size() - 2] == "one_of") at.resize(at.size() - 2);
  return at;
}
bool in_shape(const Keys& at) { return std::find(at.begin(), at.end(), "one_of") != at.end(); }

// 무엇인가를 한눈에: 물건 · 도형 · 충돌만 하는 도형 (초록 테두리) · 등
struct Look {
  std::string kind, shape, joint;  // joint: "" = 안 붙은 안의 물건, "-" = 관절을 적을 수 없는 것
  bool collides = false, visible = true;
  [[nodiscard]] std::string key() const { return kind + shape + joint + (collides ? "c" : "") + (visible ? "v" : ""); }
};
Look look_of(const Keys& at, const Json& one, bool inside) {  // inside: 물건 창 = 모두 안의 물건이다
  Look out;
  out.kind = at[at.size() - 2], out.shape = one["shape"].as_string();
  out.joint = out.kind == "objects" && inside ? one["joint"]["type"].as_string() : "-";
  out.visible = one["visible"].as_bool(true), out.collides = out.shape != "mesh" && one["collides"].as_bool(true) && one["sensed"].as_bool(true);
  return out;
}
std::optional<JointType> type_of(const std::string& joint) {
  if (joint.empty() || joint == "-") return std::nullopt;
  return joint_type(joint);
}
QIcon icon_of(const Look& look) {
  QPixmap picture(32, 32);
  picture.setDevicePixelRatio(2.0);
  picture.fill(Qt::transparent);
  QPainter painter(&picture);
  painter.setRenderHint(QPainter::Antialiasing);
  if (look.kind == "lights") {
    painter.setPen(Qt::NoPen), painter.setBrush(QColor(255, 214, 90));
    painter.drawEllipse(QRectF(4.5, 4.5, 7, 7));
    painter.setPen(QPen(QColor(255, 214, 90), 1.3));
    for (int i = 0; i < 8; ++i) painter.drawLine(QPointF(8 + 5.2 * std::cos(i * M_PI / 4), 8 + 5.2 * std::sin(i * M_PI / 4)), QPointF(8 + 7 * std::cos(i * M_PI / 4), 8 + 7 * std::sin(i * M_PI / 4)));
  } else if (look.kind == "robots") {
    const QColor color(90, 200, 230);
    painter.setPen(QPen(color, 1.3)), painter.setBrush(QColor(color.red(), color.green(), color.blue(), 90));
    painter.drawRoundedRect(QRectF(2.5, 5, 11, 8), 2, 2);
    painter.drawLine(QPointF(8, 5), QPointF(8, 2)), painter.drawEllipse(QPointF(5.7, 9), 0.9, 0.9), painter.drawEllipse(QPointF(10.3, 9), 0.9, 0.9);
  } else if (look.kind == "objects") {  // 안의 물건은 그 관절의 색으로 뼈, 맨 위 물건은 상자
    const QColor color = look.joint == "-" ? QColor(255, 170, 80) : color_of(type_of(look.joint));
    painter.setPen(QPen(color, 1.3)), painter.setBrush(look.joint == "-" || !look.joint.empty() ? QColor(color.red(), color.green(), color.blue(), 90) : Qt::NoBrush);
    if (look.joint == "-") painter.drawPolygon(QPolygonF{{8, 2}, {13.5, 5}, {13.5, 11}, {8, 14}, {2.5, 11}, {2.5, 5}});
    else painter.drawPolygon(QPolygonF{{3, 13}, {4, 8}, {13.5, 2.5}, {8, 12}}), painter.drawEllipse(QPointF(3.4, 12.6), 1.6, 1.6);
  } else {
    const bool only = look.collides && !look.visible;
    const QColor color = only ? QColor(70, 220, 120) : QColor(170, 185, 205);
    painter.setPen(QPen(color, 1.4, only ? Qt::DashLine : Qt::SolidLine)), painter.setBrush(only ? QColor(70, 220, 120, 50) : QColor(170, 185, 205, look.visible ? 70 : 0));
    if (look.shape == "sphere") painter.drawEllipse(QRectF(2.5, 2.5, 11, 11));
    else if (look.shape == "capsule") painter.drawRoundedRect(QRectF(4.5, 2, 7, 12), 3.5, 3.5);
    else if (look.shape == "cylinder") painter.drawRoundedRect(QRectF(3.5, 2.5, 9, 11), 4.5, 2);
    else if (look.shape == "mesh") painter.drawPolygon(QPolygonF{{8, 2}, {14, 13}, {2, 13}}), painter.drawLine(QPointF(8, 2), QPointF(8, 13));
    else painter.drawRect(QRectF(3, 3, 10, 10));
  }
  return QIcon(picture);
}

// 줄을 끌어 다른 물건에 놓으면 그 안으로. 옮기는 것은 문서가 한다 (나무는 다시 채워진다)
class Tree : public QTreeWidget {
 public:
  std::function<void(const Keys&, const Keys&)> carried;
  void dropEvent(QDropEvent* event) override {
    auto* to = itemAt(event->position().toPoint());
    if (to != nullptr && currentItem() != nullptr) {
      const Keys from = keys_of(currentItem()), into = object_of(keys_of(to));
      QMetaObject::invokeMethod(this, [this, from, into] { carried(from, into); }, Qt::QueuedConnection);
    }
    event->setDropAction(Qt::IgnoreAction);
    event->accept();
  }
};
}  // namespace

Outline::Outline(Documents& documents, Whole whole, QWidget* parent) : QWidget(parent), documents_(documents), whole_(whole) {
  find_ = new QLineEdit;
  find_->setPlaceholderText(i18n::tr("srf-simulator.editor.find"));
  find_->setClearButtonEnabled(true);
  auto* tree = new Tree;
  tree->carried = [this](const Keys& from, const Keys& into) { emit dropped(from, into); };
  tree_ = tree;
  tree_->setHeaderHidden(true);
  tree_->setIconSize({16, 16});
  if (whole_ == Whole::Object) {  // 둘째 칸 = 어떻게 붙었나
    tree_->setColumnCount(2);
    tree_->header()->setStretchLastSection(false);
    tree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    tree_->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    tree_->setDragDropMode(QAbstractItemView::InternalMove);
  }
  tree_->setIndentation(14);
  tree_->setContextMenuPolicy(Qt::CustomContextMenu);
  tree_->setExpandsOnDoubleClick(false);
  tree_->setEditTriggers(QAbstractItemView::EditKeyPressed);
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
  connect(tree_, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* item, int column) {
    if (filling_ || column != 0) return;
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
  Json written;
  try {
    written = documents_.written(path_);
  } catch (const std::exception&) {
    return;
  }
  const auto own = [&](const Keys& at) {  // 이 모양이 따로 적은 것인가
    const Json one = in_shape(at) ? Documents::at(written, at) : Json();
    return one.is_object() && !one.as_object().empty();
  };
  std::vector<std::pair<Keys, std::string>> rows;
  walk(all, {}, whole_ == Whole::Object, shape_, [&](const Keys& at, const Json& one) { rows.emplace_back(at, look_of(at, one, whole_ == Whole::Object).key() + (one.is_null() ? "-" : own(at) ? "o" : "")); });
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
    walk(all, {}, whole_ == Whole::Object, shape_, [&](const Keys& at, const Json& one) {
      auto* item = items[at] = new QTreeWidgetItem(items.at(row_of(Keys(at.begin(), at.end() - 2))), {QString::fromStdString(at.back())});
      item->setData(0, kAt, pack(at));
      item->setFlags(item->flags() | Qt::ItemIsEditable);
      const std::string& kind = at[at.size() - 2];
      const char* what = kind == "parts" ? i18n::tr("srf-simulator.editor.a_part") : kind == "lights" ? i18n::tr("srf-simulator.editor.a_light") : kind == "robots" ? i18n::tr("srf-simulator.editor.a_robot") : i18n::tr("srf-simulator.editor.an_object");
      item->setToolTip(0, one["shape"].is_string() ? QString("%1 (%2)").arg(what, QString::fromStdString(one["shape"].as_string())) : QString(what));
      const Look look = look_of(at, one, whole_ == Whole::Object);
      item->setIcon(0, icon_of(look));
      if (look.joint != "-") {
        item->setText(1, i18n::tr(look.joint.empty() ? "srf-simulator.editor.not_joined" : choice_label(look.joint)));
        item->setForeground(1, color_of(type_of(look.joint)));
      } else if (kind == "parts" && look.collides && !look.visible) {
        item->setText(1, i18n::tr("srf-simulator.editor.collision"));
        item->setForeground(1, QColor(70, 220, 120));
      }
      if (one.is_null()) {  // 이 모양에서 뺐다
        QFont font = item->font(0);
        font.setStrikeOut(true);
        item->setFont(0, font), item->setForeground(0, QColor(110, 114, 122));
        item->setText(1, i18n::tr("srf-simulator.editor.taken_away"));
        item->setFlags(item->flags() & ~Qt::ItemIsEditable);
      } else if (in_shape(at) && !own(at)) {
        item->setForeground(0, QColor(130, 134, 142));  // 기본 모양에서 물려받았다
      }
      if ((kind != "parts" && kind != "objects") || in_shape(at)) item->setFlags(item->flags() & ~Qt::ItemIsDragEnabled);
    });
    for (auto& [at, item] : items) item->setExpanded(first || closed.count(at) == 0);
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

void Outline::set_shape(std::uint32_t seed) {
  shape_ = seed;
  refresh();
}

void Outline::select(const Keys& at) {
  selected_ = row_of(at);
  auto* item = item_at(selected_);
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
