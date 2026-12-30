#pragma once
// 위에서 내려가 누르며 닫고 드는 두 손가락: 로봇 손가락과 같은 충돌 비트. 바닥의 (0, 0) 에서 y 로 닫는다
#include <array>
#include <string>
#include <utility>

#include "srf_simulator/world.hpp"
#include "srf_simulator/physics.hpp"

struct LiftingHand {
  static constexpr double kOpen = 0.044, kHalf = 0.045;  // m: 벌린 손가락의 안쪽 면 · 손가락 길이의 반
  srf_simulator::World& world;

  explicit LiftingHand(srf_simulator::World& in) : world(in) {
    auto& physics = *world.physics();
    mjsBody* hand = mjs_addBody(physics.world_body(), nullptr);
    slide(hand, "hand_z", 2);
    mjsGeom* palm = mjs_addGeom(hand, nullptr);
    palm->type = mjGEOM_BOX, palm->size[0] = palm->size[1] = palm->size[2] = 0.01, palm->pos[2] = 0.2, palm->mass = 0.5, palm->contype = palm->conaffinity = 0;
    for (const int side : {-1, 1}) {
      const std::string name = side < 0 ? "finger_left" : "finger_right";
      mjsBody* finger = mjs_addBody(hand, nullptr);
      mjs_setString(finger->name, name.c_str());
      mjsJoint* joint = slide(finger, name + "_slide", 1);
      joint->limited = mjLIMITED_TRUE, joint->range[0] = side < 0 ? -0.001 : -kOpen, joint->range[1] = side < 0 ? kOpen : 0.001;  // 가운데에서 맞닿아 멈춘다
      mjsGeom* pad = mjs_addGeom(finger, nullptr);
      pad->type = mjGEOM_BOX, pad->mass = 0.05;
      pad->size[0] = 0.011, pad->size[1] = 0.0035, pad->size[2] = kHalf, pad->pos[1] = side * (kOpen + 0.0035), pad->pos[2] = kHalf;
      pad->contype = srf_simulator::kRobotContype, pad->conaffinity = srf_simulator::kRobotConaffinity, pad->group = srf_simulator::kRobotGroup, pad->friction[0] = 1.0;
      physics.add_grip_body(name);
    }
    physics.changed();
  }

  // 손끝을 tip (m, 바닥에서) 으로. closed: 다 닫으라고 시킨다 (OpenArm 손과 같은 게인: 손가락 사이에 남은 만큼 힘이 된다)
  void run(double tip, bool closed, double seconds) {
    const double from = aim_;
    const int steps = static_cast<int>(seconds / 0.002);
    for (int i = 1; i <= steps; ++i) {
      aim_ = from + (tip - from) * i / steps;
      if (world.physics()->data() != nullptr) {
        push("hand_z", 0.6 * 9.81 + 4000.0 * (aim_ - 0.5 - at("hand_z")) - 100.0 * speed("hand_z"));
        push("finger_left_slide", 1400.0 * ((closed ? kOpen : 0.0) - at("finger_left_slide")) - 28.0 * speed("finger_left_slide"));
        push("finger_right_slide", 1400.0 * ((closed ? -kOpen : 0.0) - at("finger_right_slide")) - 28.0 * speed("finger_right_slide"));
      }
      world.step(0.002);
    }
  }

  // 손가락마다 그 심의 두 점 (월드): 손끝 1 cm 위와 6 cm 위
  using Core = std::array<std::array<double, 3>, 2>;
  [[nodiscard]] std::pair<Core, Core> cores() const {
    const auto of = [&](const char* finger, double side) {
      const double* at = world.physics()->data()->xpos + 3 * world.physics()->body(finger);
      const double y = at[1] + side * (kOpen + 0.0035);
      return Core{{{at[0], y, at[2] + 0.01}, {at[0], y, at[2] + 0.06}}};
    };
    return {of("finger_left", -1.0), of("finger_right", 1.0)};
  }

 private:
  static mjsJoint* slide(mjsBody* body, const std::string& name, int axis) {
    mjsJoint* joint = mjs_addJoint(body, nullptr);
    mjs_setString(joint->name, name.c_str());
    joint->type = mjJNT_SLIDE, joint->armature = 0.1;
    if (axis == 2) body->pos[2] = 0.5;
    for (int k = 0; k < 3; ++k) joint->axis[k] = k == axis ? 1.0 : 0.0;
    return joint;
  }
  [[nodiscard]] double at(const char* joint) const { return world.physics()->data()->qpos[world.physics()->model()->jnt_qposadr[world.physics()->joint(joint)]]; }
  [[nodiscard]] double speed(const char* joint) const { return world.physics()->data()->qvel[world.physics()->model()->jnt_dofadr[world.physics()->joint(joint)]]; }
  void push(const char* joint, double force) { world.physics()->data()->qfrc_applied[world.physics()->model()->jnt_dofadr[world.physics()->joint(joint)]] = force; }

  double aim_ = 0.5;
};
