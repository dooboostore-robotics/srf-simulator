#pragma once
// 문서 하나 (월드 또는 물건) 를 보여 주는 3D 화면. 물리는 돌리지 않는다: 파일에 적힌 자리 그대로.
//   누르면 고르고, 고른 것은 끌어서 옮긴다 (Shift = 위아래, Alt = 돌리기). 물건 문서에서는 부품이 하나씩 골라진다
#include <QTimer>
#include <QWidget>

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "documents.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/world.hpp"

namespace srf_engine {
class Node;
}

namespace srf_simulator::editor {

class Stage : public QWidget {
  Q_OBJECT

 public:
  enum class Kind { World, Object };
  Stage(Documents& documents, srf_engine::Node& node, Kind kind, QWidget* parent = nullptr);

  void show_document(const std::string& path);
  void select(const Keys& at);  // 문서 안의 자리: {"objects", "desk"} · {"parts", "leg_1"}
  void look_at_all();           // 다 보이게
  void set_shape(std::uint32_t seed);  // 물건 문서: one_of 가운데 볼 모양
  [[nodiscard]] std::uint32_t shape() const { return shape_; }
  [[nodiscard]] int shapes() const { return shapes_; }
  // 다음에 누르는 자리를 받는다 (물건 놓기). 빈 함수 = 그만둔다
  void ask_place(std::function<void(const render::Vec3&)> done);

 signals:
  void selected(const srf_simulator::editor::Keys& at);  // 화면에서 골랐다. 비었다 = 빈 곳
  void failed(const QString& why);                       // "" = 괜찮다. 틀린 글이면 마지막으로 맞던 모습을 그대로 둔다
  void loaded();

 private:
  void reload();
  void draw();
  void show_scene();  // instances_ 를 화면으로 (고른 것은 물들이고, 끄는 것은 옮겨서)
  bool eventFilter(QObject* watched, QEvent* event) override;  // 놓으면 끈 만큼을 문서에 적는다
  void drag(int id, std::optional<double> x, std::optional<double> y, std::optional<double> z, std::optional<double> yaw);

  // 화면의 조각 하나하나가 문서의 어디인가. id = 번호 + 1
  struct Target {
    Keys at;
    ObjectPose pose;                 // 문서에 적힌 (부모 기준) 자리
    srf_engine::msgs::Transform parent;  // 그 부모의 세상 자리
  };
  [[nodiscard]] render::Vec3 place_of(int id) const;
  int target(const Keys& at, const ObjectPose& pose, const srf_engine::msgs::Transform& parent);

  Documents& documents_;
  Kind kind_;
  std::string path_;
  QTimer reload_;
  std::unique_ptr<World> world_;
  WorldConfig config_;
  std::map<std::string, std::shared_ptr<render::RobotMesh>> robots_;  // urdf → 메시
  std::vector<Target> targets_;
  std::vector<render::Instance> instances_, overhead_;
  Keys selected_;
  std::uint32_t shape_ = 0;
  int shapes_ = 1;
  struct Dragged {
    int id;
    ObjectPose pose;  // 부모 기준
    srf_engine::Json written;     // 문서에 적을 pose
  };
  std::optional<Dragged> dragged_;  // 끄는 동안은 그림만 옮긴다 (큰 월드를 다시 읽으면 0.2 초)
  double span_ = 1.5;               // 물건의 크기 (좌표계 화살표 길이)
  bool look_ = true;  // 처음 그릴 때 다 보이게
  std::function<void(const render::Vec3&)> place_;
  SnapshotStore snapshots_;
  SharedScene scene_;
};

}  // namespace srf_simulator::editor
