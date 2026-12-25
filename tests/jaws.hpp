#pragma once
// 눌러 보는 두 판: 로봇 손가락과 같은 충돌 비트, 양쪽에서 같은 힘으로 조인다
#include <algorithm>
#include <array>
#include <string>

#include "srf_simulator/physics.hpp"

struct Jaws {
  srf_simulator::Physics& physics;

  Jaws(srf_simulator::Physics& world, double z) : physics(world) {
    for (const int side : {-1, 1}) {
      mjsBody* body = mjs_addBody(physics.world_body(), nullptr);
      body->pos[0] = side * 0.05, body->pos[2] = z;
      mjsJoint* joint = mjs_addJoint(body, nullptr);
      mjs_setString(joint->name, name(side).c_str());
      joint->type = mjJNT_SLIDE;
      joint->axis[0] = 1.0, joint->axis[1] = joint->axis[2] = 0.0, joint->damping = 20.0;
      mjsGeom* pad = mjs_addGeom(body, nullptr);
      pad->type = mjGEOM_BOX, pad->mass = 0.05;
      pad->size[0] = 0.004, pad->size[1] = 0.015, pad->size[2] = 0.012;
      pad->contype = srf_simulator::kRobotContype, pad->conaffinity = srf_simulator::kRobotConaffinity, pad->group = srf_simulator::kRobotGroup;
      pad->friction[0] = 1.0, pad->condim = 4;
    }
    physics.changed();
  }
  static std::string name(int side) { return side < 0 ? "jaw_left" : "jaw_right"; }
  void push(double force) {
    if (physics.model() == nullptr) return;
    auto* data = const_cast<mjData*>(physics.data());
    for (const int side : {-1, 1}) data->qfrc_applied[physics.model()->jnt_dofadr[physics.joint(name(side))]] = -side * force;
  }
  // 두 판 안쪽 면 사이 (m)
  [[nodiscard]] double gap() const {
    const auto at = [this](int side) { return physics.data()->qpos[physics.model()->jnt_qposadr[physics.joint(name(side))]] + side * 0.05; };
    return at(1) - at(-1) - 0.008;
  }
};
