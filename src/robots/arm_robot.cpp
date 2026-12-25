#include "srf_simulator/robots/arm_robot.hpp"

#include <algorithm>

#include "srf_engine/util/i18n.hpp"
#include "srf_simulator/robots/flying_robot.hpp"

namespace srf_simulator::robots {

namespace i18n = srf_engine::i18n;

namespace {
const ArmConfig& arm_of(const RobotConfig& robot) {
  if (!robot.arm) throw i18n::Error("robots.%s: has no arm", robot.name.c_str());
  return *robot.arm;
}
}  // namespace

ArmRobot::ArmRobot(const RobotConfig& robot, std::string urdf_path, bool noisy, std::optional<std::uint32_t> seed, const Packages& packages)
    : WheeledRobot(robot, std::move(urdf_path), noisy, seed, packages), arm_(arm_of(robot), WheeledRobot::urdf_path(), robot.body.link, packages), encoder_offset_(arm_.joint_count(), 0.0) {}

void ArmRobot::tick_parts(Physics* physics, double /*time*/, double dt) { arm_.tick(physics, dt); }

void ArmRobot::sync(const Physics& physics) {
  WheeledRobot::sync(physics);
  arm_.sync(physics, world, this);
  std::lock_guard<std::mutex> lock(readings_mutex_);
  if (status_delay() > 0.0) readings_line_.push(now(), arm_.state(), status_delay());
  else readings_line_.clear();
}

void ArmRobot::links_changed(const LinkConfigs& next, const LinkConfigs& before) {
  const auto& names = arm_.names();
  const std::size_t count = arm_.joint_count();
  const auto joints = joints_of_links(urdf_path());
  std::vector<double> offset(count, 0.0);
  std::vector<std::optional<double>> start(names.size());
  for (const auto& [name, link] : next) {
    if (!link.encoder_offset && !link.joint_position) continue;
    const std::string joint = joints.at(name);  // 관절이 있는 link 인지는 읽을 때 보았다
    const auto i = static_cast<std::size_t>(std::find(names.begin(), names.end(), joint) - names.begin());
    if (link.encoder_offset && i >= count) throw i18n::Error("%s: only the joints of the arm (%s to %s) have joint.encoder.offset", name.c_str(), names.front().c_str(), names[count - 1].c_str());
    if (const auto& hand = arm_.config().gripper; hand && name == hand->right) throw i18n::Error("%s: the right finger follows the left one (write joint.position at %s)", name.c_str(), hand->left.c_str());
    if (link.encoder_offset) offset[i] = *link.encoder_offset;
    const auto old = before.find(name);
    if (link.joint_position && i < names.size() && (old == before.end() || old->second.joint_position != link.joint_position)) start[i] = link.joint_position;
  }
  arm_.start_at(start);
  auto target = arm_.target();
  std::lock_guard<std::mutex> lock(readings_mutex_);
  if (commanded_) {  // 모터는 읽는 각을 지킨다: 영점이 바뀌면 참 각이 움직인다
    for (std::size_t i = 0; i < count; ++i) target[i] += encoder_offset_[i] - offset[i];
    arm_.set_controller_target(target);
  }
  encoder_offset_ = offset;
}

mounts::ArmState ArmRobot::arm_state() const {
  std::lock_guard<std::mutex> lock(readings_mutex_);
  auto out = readings_line_.empty() ? arm_.state() : readings_line_.read(now() - status_delay(), [](const mounts::ArmState& a, const mounts::ArmState& b, double mix) {
    auto blended = b;
    const auto blend = [&](std::vector<double>& to, const std::vector<double>& from) {
      for (std::size_t i = 0; i < to.size(); ++i) to[i] = from[i] * (1.0 - mix) + to[i] * mix;
    };
    blend(blended.position, a.position), blend(blended.velocity, a.velocity), blend(blended.effort, a.effort);
    return blended;
  });
  for (std::size_t i = 0; i < encoder_offset_.size(); ++i) out.position[i] += encoder_offset_[i], out.effort[i] *= current_ratio();
  return out;
}

std::map<std::string, double> ArmRobot::joint_positions() const {
  auto joints = WheeledRobot::joint_positions();
  arm_.add_joint_positions(joints);
  return joints;
}

void ArmRobot::set_arm_command(const std::vector<double>& target) {
  Joints q = target;
  q.resize(arm_.names().size(), 0.0);
  later([this, q] {
    Joints actual = q;
    std::lock_guard<std::mutex> lock(readings_mutex_);
    for (std::size_t i = 0; i < encoder_offset_.size(); ++i) actual[i] -= encoder_offset_[i];
    commanded_ = true;
    arm_.set_controller_target(actual);
  });
}

std::array<double, 3> ArmRobot::tcp_world() const {
  const auto* physics = world != nullptr ? world->physics() : nullptr;
  if (physics == nullptr || physics->model() == nullptr) return {pose.x, pose.y, 0.0};
  return arm_.tcp_world(physics);
}

std::unique_ptr<SimulatorRobot> make_robot(const ObjectConfig& body, const RobotConfig& robot) {
  if (robot.fly) return std::make_unique<FlyingRobot>(body, robot);
  if (robot.arm) return std::make_unique<ArmRobot>(body, robot);
  return std::make_unique<WheeledRobot>(body, robot);
}

}  // namespace srf_simulator::robots
