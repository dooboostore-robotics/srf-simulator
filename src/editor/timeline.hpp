#pragma once
// 고른 물건의 animation: 키를 놓고 · 끌고 · 지우고 · 값을 고치며, 눈금을 끌어 그 순간을 본다. animation 이 없으면 숨는다
#include <QWidget>

#include <optional>
#include <string>
#include <vector>

#include "documents.hpp"

class QHBoxLayout;
class QLabel;
class QToolButton;

namespace srf_simulator::editor {

class Timeline : public QWidget {
  Q_OBJECT

 public:
  explicit Timeline(Documents& documents, QWidget* parent = nullptr);
  void show_node(const std::string& path, const Keys& at);
  void stop();  // 미리보기를 끈다

 signals:
  void held(std::optional<double> progress);  // 그 순간의 모습으로. 없음 = 원래대로
  void played(bool on);
  void failed(const QString& why);

 private:
  struct Key {
    std::string name;  // from · 40% · to
    double at;
  };
  void refresh();
  void show_values();
  void change(const std::function<void()>& what);
  void add_key(double at);
  bool eventFilter(QObject* watched, QEvent* event) override;
  void paint_ruler();
  [[nodiscard]] double progress_at(double x) const;
  [[nodiscard]] double x_of(double progress) const;
  [[nodiscard]] Keys in(const std::string& key) const;  // keyframes 안의 자리

  Documents& documents_;
  std::string path_;
  Keys at_;
  bool jointed_ = false, slides_ = false;
  double duration_ = 1.0;
  std::vector<Key> keys_;
  std::string chosen_;  // 고른 키
  std::optional<double> now_;
  bool dragging_ = false;
  int drags_ = 0;
  QWidget* ruler_;
  QWidget* values_;
  QHBoxLayout* value_line_;
  QToolButton* play_;
};

}  // namespace srf_simulator::editor
