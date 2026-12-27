#pragma once
// 편집기의 창 둘. 배치는 같다: 왼쪽 = 든 것, 가운데 = 3D, 오른쪽 = 고른 것의 속성. 시작 창 (월드) 은 아래에 파일 목록이 더 있다
#include <QMainWindow>

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "documents.hpp"
#include "fields.hpp"
#include "stage.hpp"

class QApplication;
class QCloseEvent;
class QLabel;
class QSpinBox;
class QTabBar;
class QMenu;
class QPlainTextEdit;
class QToolBar;
class QToolButton;

namespace srf_simulator::editor {

class Inspector;
class Library;
class Outline;
class Timeline;

void dress(QApplication& application);  // 어두운 편집기 색

// 저장할지, 덮어쓸지 다른 이름으로 쓸지 묻는다. 라이브러리가 주는 파일은 다른 이름으로만. 저장한 파일 ("" = 그만뒀다)
std::string save_with_question(QWidget* parent, Documents& documents, const std::string& path);
std::string save_as_with_question(QWidget* parent, Documents& documents, const std::string& path);

class DocumentWindow : public QMainWindow {
  Q_OBJECT

 public:
  [[nodiscard]] const std::string& path() const { return path_; }
  void choose(const Keys& at);  // 세 곳 (든 것 · 3D · 속성) 이 같은 것을 고른다

 signals:
  void language_wanted(const QString& language);
  void open_wanted(const QString& path);  // 물건 파일을 편집 창으로

 protected:
  DocumentWindow(Documents& documents, srf_engine::Node& node, Whole whole);
  void show_document(const std::string& path);
  void show_title();
  void node_menu(QMenu& menu, const Keys& at);
  void animation_menu(QMenu& menu, const Keys& at);
  [[nodiscard]] std::optional<Keys> mover(const Keys& wanted) const;
  void show_timeline();
  QToolButton* motion_button();  // 도구 막대의 "움직임": 고른 것에 넣기 · 고치기 · 지우기
  QToolButton* dice(const std::function<void()>& roll);  // seed 다시 뽑기
  void joint_menu(QMenu& menu, const Keys& at);  // 어떻게 붙었나 (물건 창의 안의 물건 · 부품)
  void add_language();  // 맨 끝의 메뉴: 언어 고르기
  void add_export();  // File 메뉴의 "내보내기"
  void exported(const std::string& file, const std::vector<std::string>& notes);
  void guarded(const std::function<void()>& what);
  void paint(const std::string& picture, Keys at);  // 그 모양에 그림을 입힌다
  void take_out(const Keys& at);  // 월드에 바로 적힌 물건: 물어보고 제 파일로 떼어 연다
  void edit_source(const Keys& at);  // 물려받는 파일을 연다
  void duplicate(const Keys& at);
  void remove(const Keys& at);
  void rename(const Keys& at, const std::string& name);
  [[nodiscard]] std::vector<std::string> robots_of(const std::string& object) const;  // 이 물건을 몸으로 쓰는 로봇들
  [[nodiscard]] Keys shape_at(Keys object) const;  // 지금 모양의 부품이 적힐 자리: 물건 자신, 또는 그 one_of 의 모양
  [[nodiscard]] Keys in_shape(const Keys& at) const;  // 같은 것의 지금 모양에서의 자리
  void add_shapes(const std::function<void()>& add_seed);  // 둘째 줄: 모양 (물건) · 배치 (월드) 의 탭과 seed
  void show_shapes();                                      // 탭을 문서에 맞춘다
  void add_shape(const srf_engine::Json& value);
  virtual void go(std::uint32_t seed) = 0;                 // 이 seed 의 모양 · 배치를 보고 고친다
  [[nodiscard]] std::string free_name(const Keys& in, const std::string& base) const;  // base_1, base_2 …

  Documents& documents_;
  srf_engine::Node& node_;
  Whole whole_;
  std::string path_;
  Keys chosen_;
  std::uint32_t shape_ = 0;  // 고치고 있는 모양 · 배치 (0 = 원본)
  QTabBar* tabs_ = nullptr;
  QLabel* tried_ = nullptr;
  QToolBar* shapes_ = nullptr;
  Stage* stage_;
  Outline* outline_;
  Timeline* timeline_;
  Inspector* inspector_;
  QPlainTextEdit* text_;
  QLabel* problem_;
  QToolBar* bar_;
  QMenu *file_, *edit_, *view_;
};

class ObjectWindow : public DocumentWindow {
  Q_OBJECT

 public:
  ObjectWindow(Documents& documents, srf_engine::Node& node, const std::string& path);
  void look_like(const ObjectWindow& other);  // 같은 자리 · 같은 모양 탭 · 같은 고름

 private:
  void go(std::uint32_t seed) override;

  QSpinBox* try_ = nullptr;  // seed 넣어 보기
};

class MainWindow : public DocumentWindow {
  Q_OBJECT

 public:
  MainWindow(Documents& documents, srf_engine::Node& node, const std::string& world = {});  // "" = 빈 월드
  [[nodiscard]] MainWindow* again();  // 지금 언어로 다시 만든 같은 창: 문서는 그대로다 (저장 안 한 것도). 이 창은 사라진다
  void open(const std::string& path);  // 월드면 이 창에, 물건이면 편집 창에
  std::string import_file(const std::string& path);  // USD 면 내 물건으로 바꾸어 목록에 넣고 그 파일을, 아니면 그대로. "" = 못 했다 (까닭은 말했다)
  void load(const std::string& path);  // 월드면 이 창에, 물건이면 목록에 (고른 채로)
  void open_world(const std::string& path);
  ObjectWindow* open_object(const std::string& path);
  void new_world();
  void place(const std::string& object, const render::Vec3& at);

 protected:
  void closeEvent(QCloseEvent* event) override;

 private:
  void packages();
  void add_pictures(const QStringList& files);  // 그림을 목록에 등록한다: 있는 자리만 기억하고, 복사는 다른 이름으로 저장할 때
  void moved(const std::string& from, const std::string& to);

  Library* library_;
  std::map<std::string, ObjectWindow*> windows_;
  void add_seed();  // 둘째 줄: 배치의 탭과 월드의 seed
  void write_seed(const QString& text);  // "" = 안 적는다
  void go(std::uint32_t seed) override;
  void add_play();  // 위쪽 가운데: 플레이 · 잠깐 멈춤 · 배속 · 시각
};

}  // namespace srf_simulator::editor
