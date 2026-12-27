#pragma once
// 쓸 수 있는 파일의 목록: 왼쪽에서 묶음을 고르고, 그림을 끌어다 3D 화면에 놓는다. 그림은 뒤에서 그려 디스크에 남긴다
#include <QIcon>
#include <QThreadPool>
#include <QWidget>

#include <map>
#include <string>
#include <vector>

#include "documents.hpp"

class QLineEdit;
class QListWidget;
class QListWidgetItem;

namespace srf_simulator::editor {

class Library : public QWidget {
  Q_OBJECT

 public:
  explicit Library(Documents& documents, QWidget* parent = nullptr);
  ~Library() override;

  // 파일을 목록에 넣고 (package 밖이면 내 파일로 기억한다) 고른다
  void show_file(const std::string& path);
  void remember(const std::string& path);
  void forget(const std::string& path);                    // 내 파일 목록에서 뺀다 (파일은 그대로)
  [[nodiscard]] static bool mine(const std::string& path);  // 내 파일로 기억한 것인가
  void set_open(const std::string& world);  // 지금 열린 월드: 굵게

 signals:
  void activated(const QString& path, bool world);
  void pictures_dropped(const QStringList& files);  // 그림 파일을 목록에 끌어다 놓았다
  void menu_wanted(const QString& path, bool world, const QPoint& global);

 private:
  void dragEnterEvent(QDragEnterEvent* event) override;
  void dropEvent(QDropEvent* event) override;
  struct Group {
    QString name;
    bool world;
    std::vector<std::string> files;
  };
  void read_groups();
  void show_items();
  void mark();
  void want_picture(QListWidgetItem* item, const std::string& path, bool world);

  Documents& documents_;
  std::vector<Group> groups_;
  std::string open_;
  std::map<std::string, QIcon> pictures_;  // 경로 → 그림 (이번에 읽은 것)
  QListWidget *names_, *items_;
  QLineEdit* find_;
  QThreadPool pool_;
};

}  // namespace srf_simulator::editor
