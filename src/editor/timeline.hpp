#pragma once
// 고른 물건의 움직임을 만드는 곳. 시간 막대를 옮기고 화면에서 물건을 끌면 그 순간의 키가 찍힌다.
//   줄 하나 = 자리나 회전의 값 하나 (관절이면 관절 값). ◆ = 적은 키, ◇ = 안 적어서 원래 자리인 처음과 끝
#include <QEvent>
#include <QWidget>

#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "curve.hpp"
#include "documents.hpp"
#include "srf_simulator/config/object_config.hpp"

class QComboBox;
class QDoubleSpinBox;
class QGridLayout;
class QLabel;
class QMouseEvent;
class QToolButton;

namespace srf_simulator::editor {

class Timeline : public QWidget {
  Q_OBJECT

 public:
  explicit Timeline(Documents& documents, QWidget* parent = nullptr);
  void show_node(const std::string& path, const Keys& at, bool movable);  // movable = 움직임을 넣을 수 있다
  void stop();  // 원래 자리로 돌아온다
  void go(double seconds);  // 시간 막대를 옮긴다
  void record(const std::map<std::string, double>& values, const std::string& tag = {});  // 시간 막대의 순간에 적는다
  void press(int key, Qt::KeyboardModifiers with);

 signals:
  void held(std::optional<double> progress);  // 그 순간의 모습으로. 없음 = 원래대로
  void played(bool on);
  void wanted();  // 아직 없는 움직임을 만들어 달라
  void failed(const QString& why);

 public slots:
  void progress(double progress);  // 돌려 보는 동안 막대가 따라간다

 private:
  struct Key {
    double time;  // s
    std::map<std::string, double> values;
    std::string easing = {};  // 다음 키까지의 속도 곡선. "" = 움직임 전체의 것
  };
  using Mark = std::pair<long, std::string>;  // 고른 키 하나: ms · 줄
  void refresh();
  void show_values();
  void write(std::vector<Key> keys, double duration, const std::string& tag);
  void add_key(double time, const std::vector<std::string>& tracks);
  void remove_marked();
  void copy();
  void paste();
  static Key& join(std::vector<Key>& keys, const Key& one);  // 같은 순간의 키가 있으면 거기에
  void ease(double time);  // 이 순간이 든 구간의 속도 곡선을 고르는 창
  void set_curve(const std::string& name, const std::string& tag);  // 열린 구간에
  void jump(int way);  // 앞 · 뒤 키로
  bool eventFilter(QObject* watched, QEvent* event) override;
  bool mouse(const QMouseEvent& event, QEvent::Type type);
  void menu(const QPoint& at, double time, int row);
  void paint();
  [[nodiscard]] AnimationConfig config() const;
  [[nodiscard]] double value(const std::string& track, double time) const;
  [[nodiscard]] double snapped(double time) const;
  [[nodiscard]] double time_at(double x) const;
  [[nodiscard]] double x_of(double time) const;
  [[nodiscard]] std::optional<Mark> hit(const QPointF& at) const;  // 줄이 "*" = 그 순간의 모든 키
  [[nodiscard]] std::set<Mark> all_of(const Mark& mark) const;
  [[nodiscard]] Keys in(const std::string& key) const;  // keyframes 안의 자리

  Documents& documents_;
  std::string path_;
  Keys at_;
  bool movable_ = false, slides_ = false, starting_ = false;
  double duration_ = 1.0, view_ = 1.2, base_ = 0.0;  // view_ = 보이는 길이 (s): 끝 너머까지. base_ = 관절의 원래 값
  std::string easing_ = "ease";
  std::vector<Key> keys_;  // 시간 차례
  std::vector<std::string> tracks_;
  std::set<Mark> marked_;
  std::vector<Key> copied_;  // 고른 줄만
  std::optional<double> eased_;  // 속도 곡선을 고르는 중인 키의 시간
  std::string curve_tag_;
  std::optional<double> now_;
  enum class Drag { None, Head, Keys, Box } drag_ = Drag::None;
  QPointF from_, to_;
  std::vector<Key> before_;  // 끌기 시작한 때
  std::set<Mark> before_marks_;
  double grabbed_ = 0.0;
  int edits_ = 0;
  bool writing_ = false;

  QWidget *body_, *start_, *sheet_;
  QGridLayout* rows_;
  QLabel* clock_;
  Curve* curve_;
  QToolButton *record_, *play_;
  QDoubleSpinBox* length_;
  QComboBox* repeat_;
  std::vector<QDoubleSpinBox*> boxes_;
};

}  // namespace srf_simulator::editor
