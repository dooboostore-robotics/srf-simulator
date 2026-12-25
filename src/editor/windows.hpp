#pragma once
// 편집기의 창 둘: 시작 창 (빈 공간 또는 월드 하나 + 열 수 있는 파일의 목록) 과 물건 하나를 고치는 창
#include <QMainWindow>

#include <map>
#include <string>

#include "documents.hpp"

class QCloseEvent;
class QLabel;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QSpinBox;
class QTreeWidget;
class QTreeWidgetItem;

namespace srf_engine {
class Node;
}

namespace srf_simulator::editor {

class Properties;
class Stage;

// 저장할지, 덮어쓸지 다른 이름으로 쓸지 묻는다. 라이브러리가 주는 파일은 다른 이름으로만. 저장한 파일 ("" = 그만뒀다)
std::string save_with_question(QWidget* parent, Documents& documents, const std::string& path);
std::string save_as_with_question(QWidget* parent, Documents& documents, const std::string& path);

class ObjectWindow : public QMainWindow {
  Q_OBJECT

 public:
  ObjectWindow(Documents& documents, srf_engine::Node& node, std::string path, QWidget* parent = nullptr);
  [[nodiscard]] const std::string& path() const { return path_; }

 private:
  void show_title();

  Documents& documents_;
  std::string path_;
  Stage* stage_;
  Properties* properties_;
  QPlainTextEdit* text_;
  QSpinBox* shape_;
  QLabel* problem_;
};

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  MainWindow(Documents& documents, srf_engine::Node& node);
  void open(const std::string& path);  // 월드면 이 창에, 물건이면 새 창에
  void load(const std::string& path);  // 월드면 이 창에, 물건이면 목록에 (고른 채로)
  void open_world(const std::string& path);
  ObjectWindow* open_object(const std::string& path);
  void new_world();

 protected:
  void closeEvent(QCloseEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;

 private:
  void list_files();
  void mark_modified();
  void list_things();
  void open_item(QTreeWidgetItem* item);
  void place(const std::string& object);  // 다음에 누르는 자리에 놓는다
  void packages();
  void remember(const std::string& path);  // package 밖의 파일도 다음에 목록에 있게
  void moved(const std::string& from, const std::string& to);
  void show_title();
  [[nodiscard]] std::vector<std::string> robots_of(const std::string& object) const;  // 이 물건을 몸으로 쓰는 로봇들
  [[nodiscard]] std::string picked() const;  // 목록에서 고른 파일

  Documents& documents_;
  srf_engine::Node& node_;
  std::string world_;
  Stage* stage_;
  Properties* properties_;
  QTreeWidget* files_;
  QListWidget* things_;
  QLineEdit* find_;
  QLabel* problem_;
  std::map<std::string, ObjectWindow*> windows_;
};

}  // namespace srf_simulator::editor
