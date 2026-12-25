#pragma once
// 문서의 한 자리 (물건 · 부품 · 월드 전체) 의 칸들을 나무로 보이고 고친다. 굵은 칸 = 이 파일에 적힌 것, 흐린 칸 = 물려받은 것
#include <QWidget>

#include <set>
#include <string>

#include "documents.hpp"
#include "fields.hpp"

class QToolButton;
class QTreeWidget;
class QTreeWidgetItem;

namespace srf_simulator::editor {

class Properties : public QWidget {
  Q_OBJECT

 public:
  Properties(Documents& documents, Whole whole, QWidget* parent = nullptr);

  // root 아래만 보인다. hidden: 맨 위에서 뺄 칸 (다른 데 보이는 것)
  void show_document(const std::string& path, Keys root = {}, std::set<std::string> hidden = {});
  void select(const Keys& at);  // 그 칸을 펴고 고른다

 signals:
  void selected(const srf_simulator::editor::Keys& at);
  void failed(const QString& why);

 private:
  void refresh();
  void fill(QTreeWidgetItem* parent, const srf_engine::Json& value, const Keys& at);
  void edit(QTreeWidgetItem* item);        // 창으로 고르는 칸 (색 · 파일)
  void accept(QTreeWidgetItem* item);      // 적은 글을 문서로
  void add_menu();
  void remove();
  void change(const std::function<void()>& what);  // 틀리면 말하고 옛 값으로
  void set_shape(const Keys& part, const std::string& shape);  // 모양을 바꾸면 크기 칸도 같이 바뀐다
  [[nodiscard]] std::string pick_file(const std::string& field, const std::string& now);
  [[nodiscard]] Keys current() const;

  Documents& documents_;
  Whole whole_;
  std::string path_;
  Keys root_;
  std::set<std::string> hidden_;
  std::set<Keys> open_;  // 펴 둔 자리
  QTreeWidget* tree_;
  QToolButton *add_, *remove_;
  bool filling_ = false;
};

}  // namespace srf_simulator::editor
