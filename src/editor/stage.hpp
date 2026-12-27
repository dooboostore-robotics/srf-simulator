#pragma once
// 문서 하나 (월드 또는 물건) 를 보여 주는 3D 화면. 파일에 적힌 자리 그대로 보이고, play() 하는 동안만 물리가 돈다 (문서는 그대로다).
//   누르면 고르고, 고른 것은 손잡이나 몸통을 끌어 옮긴다. 목록에서 파일을 끌어 오면 놓일 자리에 미리 보인다
#include <QTimer>
#include <QWidget>

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "documents.hpp"
#include "drawing.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/shared_scene.hpp"

namespace srf_engine {
class Node;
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
  void set_shape(std::uint32_t seed);  // 물건 문서: one_of 가운데 볼 모양
  [[nodiscard]] int shapes() const { return shapes_; }
  void set_snap(bool on) { snap_ = on; }  // 끌 때 5 cm · 15° 에 맞춘다
  void set_grid(bool on);                 // 바닥 눈금 (1 m)
  [[nodiscard]] render::Vec3 middle() const;  // 화면 가운데에 보이는 자리

 
  // 월드를 돌려 본다: 떨어지고 부딪히고, 끌면 밀리고, 고른 로봇은 키보드로 몬다. stop() 하면 문서의 모습으로 돌아온다
  bool play(double speed);
  void stop();
  void set_speed(double speed) { if (play_) play_->runner->set_speed(speed); }  // 0 = 잠깐 멈춤
  [[nodiscard]] bool playing() const { return play_ != nullptr; }

 signals:
  void played(double seconds);  // 도는 동안 화면이 바뀔 때마다. 월드의 시각
  void stopped();
  void selected(const srf_simulator::editor::Keys& at);   // 화면에서 골랐다. 비었다 = 빈 곳
  void activated(const srf_simulator::editor::Keys& at);  // 두 번 눌렀다
  void menu_wanted(const srf_simulator::editor::Keys& at, const QPoint& global);  // 오른쪽 클릭
  void dropped(const QString& path, double x, double y, double z);                 // 파일을 끌어다 놓았다
  void painted(const QString& picture, const srf_simulator::editor::Keys& at);       // 그림을 끌어다 놓았다. at = 커서 밑의 모양
  void failed(const QString& why);  // "" = 괜찮다. 틀린 글이면 마지막으로 맞던 모습을 그대로 둔다
  void loaded();

 private:
  bool reload();  // false = 읽히지 않는다 (까닭은 failed)
  void draw();
  // 물건 하나를 모양마다 다른 번호로 그린다. painting: 그림을 입힐 모양을 찾는다 (모양을 바로 적은 물건도 그 모양의 번호를 받는다)
  void draw_parts(const WorldObject& object, const ObjectConfig& config, const Keys& names, Keys at, std::vector<render::Instance>& out, bool painting);
  [[nodiscard]] Keys shape_under(const QPointF& at);  // 커서 밑의 모양 (부품이거나, 모양을 바로 적은 물건). 비었다 = 없다
  void show_scene();  // instances_ 를 화면으로 (고른 것은 물들이고, 끄는 것은 옮겨서)
  bool eventFilter(QObject* watched, QEvent* event) override;
  void drag(int id, std::optional<double> x, std::optional<double> y, std::optional<double> z, std::optional<double> yaw);
  void turn(int id, int axis, double by);
  void resize(int id, double by);
  void finish_drag();  // 끈 만큼을 문서에 적는다
  void look(const Box& box);
  bool preview(const QString& path);  // 끌어 오는 파일의 모습을 읽는다
  [[nodiscard]] std::pair<Keys, render::Vec3> under(const QPointF& at) const;  // 커서 밑의 것과 그 자리 (빈 곳이면 바닥)
  [[nodiscard]] render::Vec3 landing(const QPointF& at) const;  // 끌어온 것이 놓일 자리: 바닥이나 눕은 면 위
  [[nodiscard]] bool inside(int id, const Keys& at) const;                     // 그것이거나 그 안의 것

  // 화면의 조각 하나하나가 문서의 어디인가. id = 번호 + 1
  struct Target {
    Keys at;
    ObjectPose pose;                     // 문서에 적힌 (부모 기준) 자리
    srf_engine::msgs::Transform parent;  // 그 부모의 세상 자리
    double scale = 1.0;                  // 부모들의 scale 을 곱한 것: 화면의 m = 문서의 값 × 이것
  };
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
  std::vector<render::Instance> instances_, overhead_;
  Keys selected_;
  std::uint32_t shape_ = 0;
  int shapes_ = 1;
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
};

}  // namespace srf_simulator::editor
