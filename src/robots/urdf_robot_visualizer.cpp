#include "srf_simulator/robots/urdf_robot_visualizer.hpp"
#include "srf_simulator/roughness.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

#include "srf_engine/math.hpp"

namespace srf_simulator::robots {

namespace {

namespace msgs = srf_engine::msgs;
namespace math = srf_engine::math;

msgs::Transform joint_origin(const srf_engine::UrdfJoint& joint) {
  return msgs::Transform{{joint.xyz[0], joint.xyz[1], joint.xyz[2]},
                         math::from_rpy(joint.rpy[0], joint.rpy[1], joint.rpy[2])};
}

msgs::Transform joint_motion(const srf_engine::UrdfJoint& joint, double position) {
  msgs::Transform motion;
  if (joint.type == "revolute" || joint.type == "continuous") {
    const double length = std::hypot(joint.axis[0], joint.axis[1], joint.axis[2]);
    if (length > 1e-12) {
      motion.rotation = math::from_axis_angle(
          {joint.axis[0] / length, joint.axis[1] / length, joint.axis[2] / length}, position);
    }
  } else if (joint.type == "prismatic") {
    motion.translation = {joint.axis[0] * position, joint.axis[1] * position,
                          joint.axis[2] * position};
  }
  return motion;
}

std::array<double, 3> material_color(const srf_engine::UrdfRobot& robot, const std::string& name) {
  const auto found = robot.materials.find(name);
  if (found == robot.materials.end()) {
    return {0.62, 0.64, 0.70};
  }
  return {found->second[0], found->second[1], found->second[2]};
}

}  // namespace

UrdfRobotVisualizer::UrdfRobotVisualizer(std::string urdf_text)
    : robot_(srf_engine::parse_urdf(urdf_text)) {}

std::vector<RobotVisual> UrdfRobotVisualizer::visuals(
    const msgs::Pose2D& base, const std::map<std::string, double>& joints, double z) const {
  std::map<std::string, std::vector<const srf_engine::UrdfJoint*>> children;
  for (const auto& joint : robot_.joints) {
    children[joint.parent].push_back(&joint);
  }

  std::map<std::string, msgs::Transform> links;
  links[robot_.root] = msgs::Transform{{base.x, base.y, z}, math::from_yaw(base.theta)};
  const std::function<void(const std::string&)> visit = [&](const std::string& parent) {
    const auto found = children.find(parent);
    if (found == children.end()) {
      return;
    }
    for (const auto* joint : found->second) {
      double position = 0.0;
      if (const auto value = joints.find(joint->name); value != joints.end()) {
        position = value->second;
      } else if (joint->name == "gripper_right_joint") {
        if (const auto value = joints.find("gripper_left_joint"); value != joints.end()) {
          position = value->second;
        }
      }
      const msgs::Transform transform = math::compose(
          links.at(parent), math::compose(joint_origin(*joint), joint_motion(*joint, position)));
      links[joint->child] = transform;
      visit(joint->child);
    }
  };
  visit(robot_.root);

  std::vector<RobotVisual> result;
  for (const auto& link : robot_.links) {
    const auto found = links.find(link.name);
    if (found == links.end()) {
      continue;
    }
    const bool only_meshes = std::all_of(link.visuals.begin(), link.visuals.end(), [](const auto& visual) { return visual.geometry.type == srf_engine::UrdfGeometryType::Mesh; });
    for (const auto& visual : only_meshes ? link.collisions : link.visuals) {
      if (visual.geometry.type == srf_engine::UrdfGeometryType::None ||
          visual.geometry.type == srf_engine::UrdfGeometryType::Mesh) {
        continue;
      }
      const msgs::Transform transform = math::compose(
          found->second,
          msgs::Transform{{visual.xyz[0], visual.xyz[1], visual.xyz[2]},
                          math::from_rpy(visual.rpy[0], visual.rpy[1], visual.rpy[2])});
      RobotVisual part;
      part.transform = transform;
      part.color = material_color(robot_, visual.material);
      part.roughness = link.name.find("wheel") != std::string::npos ? roughness::kRubber : roughness::kPlastic;
      if (visual.geometry.type == srf_engine::UrdfGeometryType::Box) {
        part.type = RobotVisualType::Box;
        part.size = visual.geometry.size;
      } else if (visual.geometry.type == srf_engine::UrdfGeometryType::Cylinder) {
        part.type = RobotVisualType::Cylinder;
        part.radius = visual.geometry.radius;
        part.length = visual.geometry.length;
        part.sides = 24;
      } else if (visual.geometry.type == srf_engine::UrdfGeometryType::Sphere) {
        part.type = RobotVisualType::Sphere;
        part.radius = visual.geometry.radius;
      } else {
        continue;
      }
      result.push_back(std::move(part));
    }
  }
  return result;
}

}  // namespace srf_simulator::robots
