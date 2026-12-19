#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator {

// 시뮬레이션 스레드가 만드는 불변 스냅샷. 화면(Qt 스레드)은 이 값만 읽는다.
struct SnapshotObject {
  int id = -1;  // world.objects() 인덱스. 화면에서 퍽을 집어 옮길 때 쓴다.
  srf_engine::msgs::Pose2D pose;
  double radius = 0.06;
  double height = 0.04;
  double z = 0.0;
  int sides = 32;
  bool held = false;  // 그리퍼가 들고 있으면 드래그로 옮기지 않는다.
  bool is_static = false;  // 월드 지형 (WorldObject::is_static): 화면에서 집지 않는다
  std::array<double, 3> color{1.0, 1.0, 1.0};
};

// 시뮬레이터에 올린 로봇 하나 (여러 로봇: 진실 화면이 고른 로봇을 따라가고 그 라이다를 그린다)
struct SnapshotRobot {
  std::string name;  // = 그 로봇 App 이름
  srf_engine::msgs::Pose2D pose;
  double z = 0.0;    // 떠 있는 높이 (드론)
  std::vector<float> scan_ranges;  // 진실 라이다 (잡음 없음, 없으면 비었다)
  srf_engine::msgs::Pose2D scan_pose;
};

struct SimulatorSnapshot {
  double time = 0.0;
  std::vector<SnapshotRobot> robots;  // add_robot 차례 — 아래 robot_pose · command · scan 은 첫 로봇 (로봇 하나짜리 화면용)
  srf_engine::msgs::Pose2D robot_pose;
  srf_engine::msgs::Twist command;
  double left_wheel = 0.0;
  double right_wheel = 0.0;
  std::vector<SnapshotObject> objects;
  std::vector<float> scan_ranges;  // 진실 라이다 (잡음 없음)
  srf_engine::msgs::Pose2D scan_pose;
  std::vector<RobotVisual> visuals;
  std::vector<Light> lights;  // 물체들이 내는 빛 (화면용)
};

class SnapshotStore {
 public:
  void set(std::shared_ptr<const SimulatorSnapshot> snapshot);
  [[nodiscard]] std::shared_ptr<const SimulatorSnapshot> latest() const;

 private:
  mutable std::mutex mutex_;
  std::shared_ptr<const SimulatorSnapshot> latest_;
};

// SimulationRunner의 listener에서 매 스텝 부른다. 월드/로봇은 이 스레드만 만지므로
// 여기서 읽어도 안전하다. 구체 로봇은 SimulatorRobot::state()로 자신의 센서 값을 준다.
class SnapshotRecorder {
 public:
  explicit SnapshotRecorder(const World& world);
  SnapshotRecorder(const World& world, const SimulatorRobot& robot);
  void add_robot(const SimulatorRobot& robot, std::string name);

  void record();
  [[nodiscard]] SnapshotStore& store() { return store_; }
  [[nodiscard]] const SnapshotStore& store() const { return store_; }

 private:
  const World& world_;
  std::vector<std::pair<const SimulatorRobot*, std::string>> robots_;
  SnapshotStore store_;
};

}  // namespace srf_simulator
