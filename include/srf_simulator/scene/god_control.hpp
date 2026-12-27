#pragma once
// 화면의 GOD 모드: 켜면 커서가 손 (망치 · 바람 …) 이 되고 화면 아래에 도구 막대가 뜬다. 진실 화면 (SceneWindow) 과 편집기의 플레이가 같이 쓴다.
//   누르고 떼기: 치기 · 떨어뜨리기   누르고 있기: 누르기 · 바람 · 지진 · 물 · 비   오른쪽 끌기: 집어 옮기기 (놓을 때 휘두르면 던진다)
//   휠: 누르는 동안 힘, 집은 동안 높이, 아니면 확대   Alt+끌기 · 가운데 단추: 둘러보기   Ctrl+끌기: 하던 장면 편집 그대로   1–7: 도구   Esc: 그만
#include <QAction>
#include <QElapsedTimer>
#include <QEvent>
#include <QObject>
#include <QPointF>
#include <QTimer>

#include <memory>
#include <vector>

#include "srf_simulator/god.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/shared_scene.hpp"

class QButtonGroup;
class QComboBox;
class QFrame;
class QLabel;
class QSlider;

namespace srf_simulator {

class GodControl final : public QObject {
 public:
  GodControl(QWidget& view, SharedScene& scene);  // view 의 자식이 된다
  // 끼어들 시뮬레이션. nullptr = 멈췄다 (월드가 곧 사라진다)
  void run(SimulationRunner* runner);
  [[nodiscard]] QAction* action() { return &action_; }  // 켜고 끄기: 창이 제 도구 막대에 단다

 protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  void turn(bool on);
  void choose(int tool);
  void choose_object();
  void set_strength(double newton);
  void press(Qt::MouseButton button);
  void release(Qt::MouseButton button);
  void turn_view(QEvent::Type type);  // 화면에는 왼쪽 끌기 (돌리기) 로 전한다
  void follow();  // 커서의 광선 · 옆의 글 · 커서 모양
  void place();   // 도구 막대의 자리

  QWidget& view_;
  SharedScene& scene_;
  SimulationRunner* runner_ = nullptr;
  std::shared_ptr<GodLink> link_;  // 켤 때마다 새로
  std::shared_ptr<WorldObject*> god_;  // 가리키는 것은 시뮬레이션 스레드만 만진다
  QAction action_;
  GodInput input_;
  QTimer timer_;
  QPointF cursor_, pressed_at_;
  QElapsedTimer pressed_, moved_;
  bool left_ = false, looking_ = false;
  bool turning_ = false, passing_ = false;  // 오른쪽 끌기로 화면을 돌리는 중 · 그것을 화면에 전하는 중
  bool movable_ = false;  // 커서 아래가 움직일 수 있는 것이다: 아니면 끌기는 화면의 것
  unsigned ticks_ = 0;
  QFrame* bar_ = nullptr;
  QButtonGroup* tools_ = nullptr;
  QComboBox* objects_ = nullptr;
  QSlider* slider_ = nullptr;
  QLabel *strength_ = nullptr, *newtons_ = nullptr, *how_ = nullptr, *note_ = nullptr;
};

}  // namespace srf_simulator
