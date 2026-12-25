// 길을 따라가는 물건 (config 의 path): 컨베이어 벨트처럼 걸음마다 자리와 빠르기를 자유 관절에 써 넣는다. 시뮬레이션 시각으로만 가므로 되풀이하면 같다
#include <algorithm>
#include <cmath>
#include <map>

#include <mujoco/mujoco.h>

#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/robot.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kPress = 0.01;  // m: 이보다 깊이 파고들면 선다 (벽과의 사이에 낀 것을 으깨지 않는다)

// 이 몸에 딸린 부딪히는 형상을 모두 담는 상자 (몸 기준): x0 x1 y0 y1 z1
std::array<double, 5> extent_of(const mjModel& m, const mjData& d, int root) {
  std::array<double, 5> out{0.0, 0.0, 0.0, 0.0, 0.0};
  const double *at = d.xpos + 3 * root, *turn = d.xmat + 9 * root;
  for (int g = 0; g < m.ngeom; ++g) {
    if (m.body_rootid[m.geom_bodyid[g]] != root || m.geom_contype[g] == 0) continue;
    const double *box = m.geom_aabb + 6 * g, *pos = d.geom_xpos + 3 * g, *mat = d.geom_xmat + 9 * g;
    for (int corner = 0; corner < 8; ++corner) {
      double world[3], local[3];
      for (int i = 0; i < 3; ++i) {
        world[i] = pos[i] - at[i];
        for (int k = 0; k < 3; ++k) world[i] += mat[3 * i + k] * (box[k] + ((corner >> k & 1) != 0 ? box[3 + k] : -box[3 + k]));
      }
      for (int i = 0; i < 3; ++i) local[i] = turn[i] * world[0] + turn[3 + i] * world[1] + turn[6 + i] * world[2];
      out = {std::min(out[0], local[0]), std::max(out[1], local[0]), std::min(out[2], local[1]), std::max(out[3], local[1]), std::max(out[4], local[2])};
    }
  }
  return out;
}
}  // namespace

bool Solid::stiff() const {
  for (const Solid* one = this; one != nullptr; one = one->parent_) if (one->config_ && !one->config_->articulated) return true;
  return false;
}

void Solid::drive_joint(const std::string& child, double angle, double rate) {
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  const int id = physics != nullptr && physics->model() != nullptr ? physics->joint(name + "/" + child + "/joint") : -1;
  if (id < 0) return;
  physics->data()->qpos[physics->model()->jnt_qposadr[id]] = angle, physics->data()->qvel[physics->model()->jnt_dofadr[id]] = rate;
}

void Solid::follow_path(const PathConfig& path, double dt) {
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  const int id = physics != nullptr ? physics->body(body) : -1;
  if (id < 0 || physics->model()->body_jntnum[id] != 1) return;  // 아직 물리에 없다 (다음 걸음부터)
  const mjModel& m = *physics->model();
  mjData& d = *physics->data();
  waits_for_ = nullptr;
  if (!on_path_) mj_kinematics(&m, &d), on_path_ = pose, extent_ = extent_of(m, d, id);  // 모델을 막 만들었으면 자리가 아직 0 이다
  auto& at = *on_path_;

  double forward = 0.0, turn = 0.0, way = 1.0;  // way = −1: 뒤로 가는 중
  if (path.on && !path.points.empty() && !arrived_) {
    next_point_ %= path.points.size();
    const auto& goal = path.points[next_point_];
    const double dx = goal.x - at.x, dy = goal.y - at.y, left = std::hypot(dx, dy);
    way = goal.reverse ? -1.0 : 1.0;
    if (left < 1e-6) {
      if (waited_ >= goal.wait) {
        waited_ = 0.0;
        if (next_point_ + 1 == path.points.size() && !path.loop) arrived_ = true;
        else next_point_ = (next_point_ + 1) % path.points.size();
      } else {
        waited_ += dt;
      }
    } else if (const double off = std::remainder(std::atan2(way * dy, way * dx) - at.theta, 2.0 * kPi); std::abs(off) > 1e-6) {
      turn = std::clamp(off / dt, -path.turn_speed, path.turn_speed);
    } else {
      forward = std::min(path.speed, left / dt);
    }
  }
  if (forward > 0.0 || turn != 0.0) {
    std::map<int, const Solid*> others;  // 앞에 있으면 서 주는 것: 로봇 (nullptr) 과 다른 움직이는 것
    bool before_me = true;
    for (const auto& object : world->objects()) {
      if (object.get() == this) before_me = false;
      if (object.get() == this || object->body.empty()) continue;
      const auto* solid = dynamic_cast<const Solid*>(object.get());
      if (solid != nullptr ? !solid->config_ || !solid->config_->path || (solid->waits_for_ == this && !before_me) : dynamic_cast<const SimulatorRobot*>(object.get()) == nullptr) continue;  // 서로 기다리면 월드에 먼저 적힌 것이 간다
      if (const int root = physics->body(object->body); root > 0) others[m.body_rootid[root]] = solid;
    }
    bool stop = false;
    const double nose = way > 0.0 ? extent_[1] : -extent_[0];
    const double c = std::cos(at.theta), s = std::sin(at.theta);
    for (int g = 0; g < m.ngeom && forward > 0.0 && !stop; ++g) {
      if (m.geom_contype[g] == 0) continue;
      const auto other = others.find(m.body_rootid[m.geom_bodyid[g]]);
      if (other == others.end()) continue;
      const double r = m.geom_rbound[g], gx = d.geom_xpos[3 * g] - at.x, gy = d.geom_xpos[3 * g + 1] - at.y, x = way * (c * gx + s * gy), y = c * gy - s * gx, ahead = x - r - nose, open = std::max(0.0, x - nose);
      stop = x > 0.0 && ahead < path.stop_distance && y - r < extent_[3] + open && y + r > extent_[2] - open && d.geom_xpos[3 * g + 2] - r < z + extent_[4];
      if (stop) waits_for_ = other->second;
    }
    for (int i = 0; i < d.ncon && !stop; ++i) {
      const auto& contact = d.contact[i];
      if (contact.dist > -kPress || contact.geom[0] < 0 || contact.geom[1] < 0) continue;
      const bool first = m.body_rootid[m.geom_bodyid[contact.geom[0]]] == id, second = m.body_rootid[m.geom_bodyid[contact.geom[1]]] == id;
      stop = first != second && std::abs(contact.frame[2]) < 0.7;  // 바닥에 눌린 것은 아니다
    }
    if (stop) forward = turn = 0.0;
  }

  const int q = m.jnt_qposadr[m.body_jntadr[id]], v = m.jnt_dofadr[m.body_jntadr[id]];
  const double vx = way * forward * std::cos(at.theta), vy = way * forward * std::sin(at.theta);
  const std::array<double, 7> place{at.x, at.y, config_->pose.z + 0.002, std::cos(at.theta / 2.0), 0.0, 0.0, std::sin(at.theta / 2.0)};
  const std::array<double, 6> speed{vx, vy, 0.0, 0.0, 0.0, turn};
  std::copy(place.begin(), place.end(), d.qpos + q), std::copy(speed.begin(), speed.end(), d.qvel + v);
  at.x += vx * dt, at.y += vy * dt, at.theta = std::remainder(at.theta + turn * dt, 2.0 * kPi), travelled_ += forward * dt;
}

}  // namespace srf_simulator
