#pragma once
// 문서 하나 (월드 또는 물건) 를 보여 주는 3D 화면. 파일에 적힌 자리 그대로 보이고, play() 하는 동안만 물리가 돈다 (문서는 그대로다).
//   누르면 고르고, 고른 것은 손잡이나 몸통을 끌어 옮긴다. 목록에서 파일을 끌어 오면 놓일 자리에 미리 보인다
#include <QElapsedTimer>
#include <QTimer>
#include <QWidget>

#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "bones.hpp"
#include "documents.hpp"
#include "drawing.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/god_control.hpp"
#include "srf_simulator/scene/shared_scene.hpp"

namespace srf_engine {
class Node;
}

namespace srf_simulator {
class Solid;
}

namespace srf_simulator::editor {

inline constexpr const char* kFileMime = "application/x-srf-simulator-file";  // 목록에서 끌어 온 파일의 경로

class Stage : public QWidget {
  Q_OBJECT

 public:
  enum class Kind { World, Object };
  Stage(Documents& documents, srf_engine::Node& node, Kind kind, QWidget* parent = nullptr);

  void show_document(const std::string& path);
  void select(const Keys& at);   // 문서 안의 자리: {"objects", "desk"} · {"parts", "leg_1"}
  void look_at(const Keys& at);  // 그것이 다 보이게. {} = 모두
  [[nodiscard]] std::uint32_t drawn() const { return drawn_.value_or(0); }  // 월드의 seed 가 random 일 때 뽑은 수: 이 창에서는 그대로다
  void set_shape(std::uint32_t seed);  // 물건 문서: one_of 가운데 볼 모양
  void set_snap(bool on) { snap_ = on; }  // 끌 때 5 cm · 15° 에 맞춘다
  void set_grid(bool on);                 // 바닥 눈금 (1 m)
  void set_collision(bool on);  // 충돌 모양을 보고 고른다 (겉모습은 흐리게)
  void set_bones(bool on) { bones_on_ = on; }  // 안의 물건들이 이어진 모습 (물건 문서)
  void set_origins(bool on) { origins_ = on; }  // 옮기면 관절의 자리만 간다: 모양은 그대로
  void swing(bool on);  // 관절을 범위 안에서 움직여 본다 (문서는 그대로다)
  void animate(bool on);  // 고른 물건의 animation 을 돌려 본다 (문서는 그대로다)
  void hold(std::optional<double> progress);  // 그 순간의 모습으로 세워 둔다
  void look_from(double yaw, double pitch);  // 보는 방향 (rad)
  void begin(char what);  // 'g' 옮기기 · 'r' 돌리기 · 's' 크기: 마우스를 따라오고, X · Y · Z 로 축을, 숫자로 값을 정한다. 누르면 끝, Esc = 그만
  [[nodiscard]] bool jointed() const;  // 움직이는 관절이 있는가
  [[nodiscard]] render::Vec3 middle() const;  // 화면 가운데에 보이는 자리

 
  // 월드를 돌려 본다: 떨어지고 부딪히고, 끌면 밀리고, 고른 로봇은 키보드로 몬다. stop() 하면 문서의 모습으로 돌아온다
  bool play(double speed);
  void stop();
  void set_speed(double speed) { if (play_) play_->runner->set_speed(speed); }  // 0 = 잠깐 멈춤
  [[nodiscard]] bool playing() const { return play_ != nullptr; }
  [[nodiscard]] QAction* god() { return god_->action(); }  // 도는 동안 끼어드는 손

 signals:
  void played(double seconds);  // 도는 동안 화면이 바뀔 때마다. 월드의 시각
  void stopped();
  void selected(const srf_simulator::editor::Keys& at);   // 화면에서 골랐다. 비었다 = 빈 곳
  void activated(const srf_simulator::editor::Keys& at);  // 두 번 눌렀다
  void menu_wanted(const srf_simulator::editor::Keys& at, const QPoint& global);  // 오른쪽 클릭
  void point_menu_wanted(const srf_simulator::editor::Keys& at, int point, const QPoint& global);  // 길의 점에서 오른쪽 클릭
  void dropped(const QString& path, double x, double y, double z);                 // 파일을 끌어다 놓았다
  void origin_moved(const srf_simulator::editor::Keys& at, double x, double y, double z);  // set_origins 일 때 끌었다: 새로 적을 pose
  void painted(const QString& picture, const srf_simulator::editor::Keys& at);       // 그림을 끌어다 놓았다. at = 커서 밑의 모양
  void failed(const QString& why);  // "" = 괜찮다. 틀린 글이면 마지막으로 맞던 모습을 그대로 둔다
  void loaded();
  void progressed(double progress);  // animate() 하는 동안: 지금 어디인가 (0 – 1)
  void keyed(const std::map<std::string, double>& values);  // hold() 한 채로 옮기고 돌렸다: 그 순간의 값 ("" = 관절)
  void key_pressed(int key, Qt::KeyboardModifiers with);  // hold() 하는 동안의 글쇠: 타임라인의 것이다

 private:
  // 화면의 조각 하나하나가 문서의 어디인가. id = 번호 + 1
  struct Target {
    Keys at;
    ObjectPose pose;                     // 문서에 적힌 (부모 기준) 자리
    srf_engine::msgs::Transform parent;  // 그 부모의 세상 자리
    double scale = 1.0;                  // 부모들의 scale 을 곱한 것: 화면의 m = 문서의 값 × 이것
    bool object = false;                 // 안의 물건 (부품이 아니다)
    std::optional<JointConfig> joint = std::nullopt;  // 그 관절. 길이는 화면의 m
    std::optional<AnimationConfig> animation = std::nullopt;
  };
  [[nodiscard]] int lead() const;  // 세워 두고 움직임을 적고 있는 물건의 번호. 0 = 없다
  [[nodiscard]] Target aimed(int id) const;  // 끌 때의 기준: 움직임을 적고 있으면 pose = 그 순간 간 만큼, parent = 원래 자리
  bool reload();  // false = 읽히지 않는다 (까닭은 failed)
  void draw();
  // 물건 하나를 모양마다 다른 번호로 그린다. painting: 그림을 입힐 모양을 찾는다 (모양을 바로 적은 물건도 그 모양의 번호를 받는다)
  void draw_parts(const WorldObject& object, const ObjectConfig& config, Keys at, std::vector<render::Instance>& out, bool painting);
  [[nodiscard]] Keys shape_under(const QPointF& at);  // 커서 밑의 모양 (부품이거나, 모양을 바로 적은 물건). 비었다 = 없다
  void show_scene();  // instances_ 를 화면으로 (고른 것은 물들이고, 끄는 것은 옮겨서)
  bool eventFilter(QObject* watched, QEvent* event) override;
  void drag(int id, std::optional<double> x, std::optional<double> y, std::optional<double> z, std::optional<double> yaw);
  void turn(int id, int axis, double by);
  void resize(int id, double by);
  void finish_drag();  // 끈 만큼을 문서에 적는다
  void look(const Box& box);
  void add_shells(const Solid& solid, const ObjectConfig& shape, const std::function<int(const std::string& part)>& id_of);  // 부딪히는 부품들
  void add_bones();
  [[nodiscard]] std::vector<Knob> knobs(const render::Camera& camera) const;  // 고른 관절 · 도형의 손잡이
  [[nodiscard]] srf_engine::Json path_points() const;  // 고른 물건이 지나는 점들. 끄는 중이면 끈 자리로
  void pull(const QPointF& to);  // 잡은 손잡이를 끈다
  void follow(const QPointF& at);  // begin() 한 것이 커서를 따라간다
  bool type(int key, const QString& text);  // begin() 하는 동안의 글쇠
  void overlay(QPainter& painter, const render::Camera& camera);
  [[nodiscard]] bool moving() const { return swinging_.isActive() || held_; }
  [[nodiscard]] std::optional<double> progress_of(const Target& target) const;  // 미리 보는 애니메이션의 어디. 없음 = 안 움직인다
  [[nodiscard]] double swing_at(const Target& target) const;  // 움직여 보는 동안의 관절 값
  [[nodiscard]] srf_engine::msgs::Transform swung(const Keys& at) const;  // 움직여 보는 동안 그것이 원래 자리에서 간 만큼
  bool preview(const QString& path);  // 끌어 오는 파일의 모습을 읽는다
  [[nodiscard]] std::pair<Keys, render::Vec3> under(const QPointF& at) const;  // 커서 밑의 것과 그 자리 (빈 곳이면 바닥)
  [[nodiscard]] render::Vec3 landing(const QPointF& at) const;  // 끌어온 것이 놓일 자리: 바닥이나 눕은 면 위
  [[nodiscard]] bool inside(int id, const Keys& at) const;                     // 그것이거나 그 안의 것

  int target(const Keys& at, const ObjectPose& pose, const srf_engine::msgs::Transform& parent, double scale = 1.0);
  [[nodiscard]] srf_engine::msgs::Transform place_of(int id) const;  // 끄는 중이면 끈 자리

  struct Play {
    struct Frame {
      double time = 0.0;
      std::vector<render::Instance> instances, overhead;
      std::vector<render::Vec3> places;  // world.objects() 차례
    };
    std::unique_ptr<World> world;
    std::mutex mutex;
    std::optional<Frame> frame;  // 시뮬레이션 스레드가 놓고 화면 스레드가 가져간다
    std::vector<render::Vec3> places;
    double next = 0.0;                         // 다음 그림을 만들 실제 시각: 배속과 무관하게 60 Hz 까지
    std::unique_ptr<SimulationRunner> runner;  // 맨 뒤: 먼저 없어져야 (멈춰야) 한다
  };
  void show_play();
  [[nodiscard]] WorldObject* played_object(int id, std::size_t* index = nullptr) const;  // 그 조각의 맨 위 물건
  void drive(const srf_engine::msgs::Twist& twist);  // 고른 로봇 (없으면 첫 로봇) 을 몬다

  Documents& documents_;
  Kind kind_;
  std::string path_;
  QTimer reload_;
  std::unique_ptr<World> world_;
  WorldConfig config_;
  RobotMeshes robots_;
  std::vector<Target> targets_;
  std::vector<int> ids_;  // world_->objects() 차례의 번호 (0 = 그리지 않는다)
  std::vector<render::Instance> instances_, overhead_, shells_;  // shells_ = 부딪히는 모양
  std::vector<Bone> bones_, bones_shown_;
  bool collision_ = false, bones_on_ = true, origins_ = false;
  struct Pull {
    Knob knob;
    Keys at;
    std::string tag;
    double by = 0.0;
    std::optional<render::Vec3> point = std::nullopt;  // 길의 점: 놓을 때 적는다 (큰 월드를 다시 읽으면 느리다)
    JointConfig joint;        // 잡은 때의 값
    ObjectPose pose;
    srf_engine::Json part;
    srf_engine::msgs::Transform parent;
    double scale = 1.0;
    std::optional<double> key = std::nullopt;  // 세워 둔 순간의 관절 값: 놓을 때 적는다
  };
  std::optional<Pull> pull_;
  QPointF cursor_;
  struct Follow {
    char what;
    int id;
    QPointF from;
    render::Vec3 place;
    std::optional<int> axis = std::nullopt;  // x · y · z
    QString typed = {};
  };
  std::optional<Follow> follow_;
  QTimer swinging_;
  bool only_chosen_ = false;    // 고른 것의 animation 만
  std::optional<double> held_;  // 세워 둔 순간
  QElapsedTimer swung_for_;
  Keys selected_;
  std::uint32_t shape_ = 0;
  int shapes_ = 1;
  Keys layout_;  // 월드 문서: 지금 배치의 자리 ({} = 원본, {one_of, 이름})
  std::optional<std::uint32_t> drawn_;
  struct Dragged {
    int id;
    ObjectPose pose;           // 부모 기준
    srf_engine::Json written;  // 문서에 적을 pose
    double by = 1.0;           // 크기 손잡이: 문서의 몇 배로 보이는가
    std::optional<double> scale = std::nullopt;  // 문서에 적을 scale. 있으면 pose 대신 이것을 적는다
  };
  std::optional<Dragged> dragged_;  // 끄는 동안은 그림만 옮긴다 (큰 월드를 다시 읽으면 0.2 초)
  std::vector<render::Instance> coming_;  // 끌어 오는 파일의 모습 (원점에)
  std::optional<render::Vec3> coming_at_;
  std::vector<render::Instance> grid_;
  QPointF pressed_;
  double span_ = 1.5;  // 물건의 크기 (좌표계 화살표 길이)
  bool look_ = true;   // 처음 그릴 때 다 보이게
  bool snap_ = false;
  SnapshotStore snapshots_;
  SharedScene scene_;
  QTimer playing_;
  std::unique_ptr<Play> play_;
  GodControl* god_;
};

}  // namespace srf_simulator::editor
