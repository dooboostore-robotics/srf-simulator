#include "robot_bridge_node.hpp"

#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_simulator {

RobotBridgeNode::RobotBridgeNode(srf_engine::Context& context, srf_simulator::robots::robotis::TurtleBot3WafflePi& robot)
    : Node(context, "RobotBridge"), robot_(robot) {
  robot_.set_scan_callback(
      [this](const srf_engine::msgs::LaserScan& scan) { publish("scan", scan, srf_engine::QOS_SENSOR_DATA); });
  robot_.set_imu_callback([this](const srf_engine::msgs::Imu& imu) { publish("imu", imu, srf_engine::QOS_SENSOR_DATA); });
  subscribe<srf_engine::msgs::Twist>(
      "cmd_vel", [this](const srf_engine::msgs::Twist& twist) { robot_.set_command(twist); }, srf_engine::QOS_COMMAND);
  joint_states_timer_ = create_timer(0.02, [this] { publish_joint_states(); });
}

void RobotBridgeNode::publish_joint_states() {
  const auto positions = robot_.joint_positions();
  if (positions.empty()) {
    return;
  }
  srf_engine::msgs::JointState state;
  state.header.stamp = now();
  state.name.reserve(positions.size());
  state.position.reserve(positions.size());
  for (const auto& [name, position] : positions) {
    state.name.push_back(name);
    state.position.push_back(position);
  }
  publish(srf_engine::JOINT_STATES_TOPIC_NAME, std::move(state));
}

}  // namespace srf_simulator
