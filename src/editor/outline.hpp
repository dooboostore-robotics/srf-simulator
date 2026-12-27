#pragma once
// 문서에 든 것의 나무: 월드에 놓인 물건들, 물건의 부품 · 안의 물건 · 다른 모양 · 등
#include <QWidget>

#include <set>
#include <optional>
#include <string>

#include "documents.hpp"
#include "fields.hpp"

class QLineEdit;
class QTreeWidget;
class QTreeWidgetItem;

namespace srf_simulator::editor {

class Outline : public QWidget {
  Q_OBJECT

 public:
  Outline(Documents& documents, Whole whole, QWidget* parent = nullptr);
  void show_document(const std::string& path);
  void select(const Keys& at);  // {} = 문서 자신 (맨 위 줄)
  void set_shape(std::uint32_t seed);  // 물건 문서: 이 모양의 부품들을 보인다
  void rename(const Keys& at);  // 이름을 그 자리에서 고친다

 signals:
  void selected(const srf_simulator::editor::Keys& at);
  void activated(const srf_simulator::editor::Keys& at);
  void renamed(const srf_simulator::editor::Keys& at, const QString& name);
  void dropped(const srf_simulator::editor::Keys& from, const srf_simulator::editor::Keys& into);  // 끌어서 다른 물건 안으로
  void menu_wanted(const srf_simulator::editor::Keys& at, const QPoint& global);

 private:
  void refresh();
  [[nodiscard]] QTreeWidgetItem* item_at(const Keys& at) const;

  Documents& documents_;
  Whole whole_;
  std::string path_;
  std::optional<std::vector<std::pair<Keys, std::string>>> shown_;  // 지금 보이는 줄들과 그 종류: 같으면 다시 만들지 않는다
  Keys selected_;
  std::uint32_t shape_ = 0;
  QTreeWidget* tree_;
  QLineEdit* find_;
  bool filling_ = false;
};

}  // namespace srf_simulator::editor
