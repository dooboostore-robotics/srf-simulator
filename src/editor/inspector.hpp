#pragma once
// 고른 것 하나의 속성: 칸마다 맞는 입력 (숫자 · 색 · 고르기 · 파일). 각도는 도 (°) 로 보인다.
//   흐린 이름 = 물려받은 값. 이 파일에 적은 값은 ↺ 로 물려받은 값으로 돌린다 (없으면 칸을 지운다)
#include <QScrollArea>

#include <functional>
#include <string>
#include <vector>

#include "documents.hpp"
#include "fields.hpp"

class QFormLayout;
class QLabel;
class QToolButton;
class QVBoxLayout;

namespace srf_simulator::editor {

class Inspector : public QScrollArea {
  Q_OBJECT

 public:
  Inspector(Documents& documents, Whole whole, QWidget* parent = nullptr);
  void show_node(const std::string& path, const Keys& at, const QString& note = {});  // note: 이름 아래의 한 줄

 signals:
  void failed(const QString& why);
  void source_wanted(const srf_simulator::editor::Keys& at);  // 물려받는 파일을 열어 달라

 private:
  struct Row {
    Keys at;
    std::function<void(const srf_engine::Json& value)> show;
    QLabel* name;
    QToolButton* reset;
  };
  void refresh();
  void build(const srf_engine::Json& node);
  void add_rows(QFormLayout* form, const srf_engine::Json& map, const Keys& at);
  void add_pose();
  void add_seed(const srf_engine::Json& node);  // 어느 모양인가: seed 를 적거나, 모양을 고르거나, 월드에 맡긴다
  void add_row(QFormLayout* form, const Keys& at, const srf_engine::Json& value);
  QFormLayout* section(const QString& title);
  void fill_add_menu();
  void set(const Keys& at, const srf_engine::Json& value);
  void change(const std::function<void()>& what);  // 틀리면 말하고 옛 값으로
  void set_shape(const std::string& shape);        // 모양을 바꾸면 크기 칸도 같이 바뀐다
  [[nodiscard]] std::string pick_file(const std::string& field, const std::string& now);

  Documents& documents_;
  Whole whole_;
  std::string path_;
  Keys at_;
  QString note_;
  std::string kinds_;  // 보이는 칸들의 이름과 종류: 같으면 값만 바꾼다 (치던 자리가 남는다)
  std::vector<Row> rows_;
  QVBoxLayout* column_ = nullptr;
  QToolButton* add_ = nullptr;
};

}  // namespace srf_simulator::editor
