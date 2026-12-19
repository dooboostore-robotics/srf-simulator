#include "srf_simulator/snapshot.hpp"

#include <utility>

namespace srf_simulator {

void SnapshotStore::set(std::shared_ptr<const SimulatorSnapshot> snapshot) {
  std::lock_guard<std::mutex> lock(mutex_);
  latest_ = std::move(snapshot);
}

std::shared_ptr<const SimulatorSnapshot> SnapshotStore::latest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

SnapshotRecorder::SnapshotRecorder(const World& world) : world_(world) {}

SnapshotRecorder::SnapshotRecorder(const World& world, const SimulatorRobot& robot) : world_(world) { add_robot(robot, "robot"); }

void SnapshotRecorder::add_robot(const SimulatorRobot& robot, std::string name) { robots_.emplace_back(&robot, std::move(name)); }

void SnapshotRecorder::record() {
  auto snapshot = std::make_shared<SimulatorSnapshot>();
  snapshot->time = world_.time();
  const auto is_robot = [this](const WorldObject* object) {
    for (const auto& [robot, name] : robots_) {
      if (robot == object) return true;
    }
    return false;
  };
  for (std::size_t r = 0; r < robots_.size(); ++r) {
    const SimulatorRobot& robot = *robots_[r].first;
    const RobotState state = robot.state();
    snapshot->robots.push_back({robots_[r].second, robot.pose, robot.z, state.scan_ranges, state.scan_pose});
    snapshot->visuals.insert(snapshot->visuals.end(), state.visuals.begin(), state.visuals.end());
    if (r != 0) continue;  // 아래는 첫 로봇 (로봇 하나짜리 화면용)
    snapshot->robot_pose = robot.pose;
    snapshot->command = state.command;
    if (auto it = state.joints.find("wheel_left_joint"); it != state.joints.end()) {
      snapshot->left_wheel = it->second;
    }
    if (auto it = state.joints.find("wheel_right_joint"); it != state.joints.end()) {
      snapshot->right_wheel = it->second;
    }
    snapshot->scan_ranges = state.scan_ranges;
    snapshot->scan_pose = state.scan_pose;
  }

  for (std::size_t index = 0; index < world_.objects().size(); ++index) {
    const auto& object = world_.objects()[index];
    const bool robot = object && is_robot(object.get());
    if (object && !robot) object->visuals(snapshot->visuals);
    if (object) object->lights(snapshot->lights);
    // 화면에 원기둥으로 그릴 것 (sides > 0, 퍽 등) 이나 집어 옮길 수 있는 것 (지형이 아닌 물체) 만. sides <= 0 인 것은 스스로 visuals() 로 그린다
    if (!object || robot || object->height <= 0.0) continue;
    if ((object->sides <= 0 || object->radius <= 0.0) && object->is_static) continue;
    SnapshotObject body;
    body.id = static_cast<int>(index);
    body.pose = object->pose;
    body.radius = object->radius;
    body.height = object->height;
    body.z = object->z;
    body.sides = object->sides;
    body.held = object->held;
    body.is_static = object->is_static;
    body.color = object->color;
    snapshot->objects.push_back(body);
  }
  store_.set(std::move(snapshot));
}

}  // namespace srf_simulator
