#pragma once
// 문서 하나 (월드 또는 물건) 를 보여 주는 3D 화면. 물리는 돌리지 않는다: 파일에 적힌 자리 그대로.
//   누르면 고르고, 고른 것은 손잡이나 몸통을 끌어 옮긴다. 목록에서 파일을 끌어 오면 놓일 자리에 미리 보인다
#include <QTimer>
#include <QWidget>

#include <map>
#include <memory>
#include <optional>
#include <string>

#include "documents.hpp"
#include "drawing.hpp"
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

 signals:
  void selected(const srf_simulator::editor::Keys& at);   // 화면에서 골랐다. 비었다 = 빈 곳
  void activated(const srf_simulator::editor::Keys& at);  // 두 번 눌렀다
  void menu_wanted(const srf_simulator::editor::Keys& at, const QPoint& global);  // 오른쪽 클릭
  void dropped(const QString& path, double x, double y, double z);                 // 파일을 끌어다 놓았다
  void failed(const QString& why);  // "" = 괜찮다. 틀린 글이면 마지막으로 맞던 모습을 그대로 둔다
  void loaded();

 private:
  void reload();
  void draw();
  void show_scene();  // instances_ 를 화면으로 (고른 것은 물들이고, 끄는 것은 옮겨서)
  bool eventFilter(QObject* watched, QEvent* event) override;
  void drag(int id, std::optional<double> x, std::optional<double> y, std::optional<double> z, std::optional<double> yaw);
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
  };
  int target(const Keys& at, const ObjectPose& pose, const srf_engine::msgs::Transform& parent);
  [[nodiscard]] srf_engine::msgs::Transform place_of(int id) const;  // 끄는 중이면 끈 자리

  Documents& documents_;
  Kind kind_;
  std::string path_;
  QTimer reload_;
  std::unique_ptr<World> world_;
  WorldConfig config_;
  RobotMeshes robots_;
  std::vector<Target> targets_;
  std::vector<render::Instance> instances_, overhead_;
  Keys selected_;
  std::uint32_t shape_ = 0;
  int shapes_ = 1;
  struct Dragged {
    int id;
    ObjectPose pose;           // 부모 기준
    srf_engine::Json written;  // 문서에 적을 pose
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
};

}  // namespace srf_simulator::editor
