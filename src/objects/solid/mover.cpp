// 정해진 대로 움직이는 물건 (config 의 animation · path · belt · joint.walk): 걸음마다 자리와 빠르기를 관절에 써 넣는다. 시뮬레이션 시각으로만 가므로 되풀이하면 같다
#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

#include <mujoco/mujoco.h>

#include "srf_engine/math.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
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

// 한 바퀴를 positions 로 나눠 부드럽게 (Catmull-Rom). turns = 돈 바퀴 수
double CycleConfig::at(double turns) const {
  const auto& p = positions;
  const std::size_t n = p.size();
  const double way = (turns - std::floor(turns)) * static_cast<double>(n), t = way - std::floor(way);
  const std::size_t i = static_cast<std::size_t>(way) % n;
  const double a = p[(i + n - 1) % n], b = p[i], c = p[(i + 1) % n], d = p[(i + 2) % n];
  return b + 0.5 * t * (c - a + t * (2.0 * a - 5.0 * b + 4.0 * c - d + t * (3.0 * (b - c) + d - a)));
}

namespace {
// 몇 바퀴째의 어느 키 다음인가: 이것이 바뀐 걸음의 자리 차이는 빠르기가 아닐 수 있다 (처음으로 돌아감, step-end 의 건너뜀)
double stretch_of(const AnimationConfig& animation, const AnimationConfig::Moment& now) {
  return now.round * 1e4 + static_cast<double>(std::count_if(animation.keyframes.begin(), animation.keyframes.end(), [&](const auto& key) { return key.at <= now.progress; }));
}
}  // namespace

void Solid::swing(const JointConfig& joint, double time, double dt) {
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  const int id = physics != nullptr && physics->model() != nullptr ? physics->joint(name + "/joint") : -1;
  if (id < 0 || dt <= 0.0) return;
  const Solid* root = this;
  while (root->parent_ != nullptr) root = root->parent_;
  stride_ = std::clamp(stride_ + (root->travelled_ > walked_ ? 3.0 : -3.0) * dt, 0.0, 1.0), walked_ = root->travelled_;
  const double walk = joint.walk ? joint.walk->at(walked_ / joint.walk->length) : joint.position;
  const auto now = moment(time);
  if (!now && !joint.walk) return swing_.reset();  // 물리에 맡긴다
  const double rest = now ? config_->shape(seed).animation->value("", joint.position, now->progress) : joint.position;
  if (!swing_) rate_ = {};
  const double angle = stride_ * walk + (1.0 - stride_) * rest, before = std::exchange(swing_, angle).value_or(angle);
  const double part = now ? stretch_of(*config_->shape(seed).animation, *now) : round_;
  const bool jumped = std::exchange(round_, part) != part;
  if (!jumped) rate_[0] = (angle - before) / dt;
  physics->data()->qpos[physics->model()->jnt_qposadr[id]] = angle;
  physics->data()->qvel[physics->model()->jnt_dofadr[id]] = rate_[0];
}

std::optional<AnimationConfig::Moment> Solid::moment(double time) {
  if (!config_->shape(seed).animation) return std::nullopt;
  if (!animated_since_) animated_since_ = time;
  return config_->shape(seed).animation->moment(time - *animated_since_);
}

// 놓인 자리에서 keyframes 만큼 옮긴 곳 (관절이 없는 물건)
void Solid::animate(double time, double dt) {
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  const int id = physics != nullptr && physics->model() != nullptr ? physics->body(body) : -1;
  if (id < 0 || dt <= 0.0 || physics->model()->body_jntnum[id] != 1) return;
  const auto now = moment(time);
  if (!now) return animated_.reset();  // 물리에 맡긴다
  const mjModel& m = *physics->model();
  const auto at = srf_engine::math::compose(transform_of(config_->pose), offset_of(*config_->shape(seed).animation, now->progress));
  if (!animated_) rate_ = {};
  const auto before = std::exchange(animated_, at).value_or(at);
  if (const double part = stretch_of(*config_->shape(seed).animation, *now); std::exchange(round_, part) == part) {
    const auto turn = srf_engine::math::compose(srf_engine::math::inverse(before), at).rotation;  // 몸 기준
    const double k = (turn.w < 0.0 ? -2.0 : 2.0) / dt;
    rate_ = {(at.translation.x - before.translation.x) / dt, (at.translation.y - before.translation.y) / dt, (at.translation.z - before.translation.z) / dt, k * turn.x, k * turn.y, k * turn.z};
  }
  const std::array<double, 7> place{at.translation.x, at.translation.y, at.translation.z, at.rotation.w, at.rotation.x, at.rotation.y, at.rotation.z};
  std::copy(place.begin(), place.end(), physics->data()->qpos + m.jnt_qposadr[m.body_jntadr[id]]);
  std::copy(rate_.begin(), rate_.end(), physics->data()->qvel + m.jnt_dofadr[m.body_jntadr[id]]);
}

namespace {
constexpr double kDrum = 0.05;  // m, 벨트가 도는 드럼의 반지름
constexpr double kTurn = 0.005;  // m: 벨트의 그림이 한 번에 밀리는 거리
double wrap(double value, double length) { return value - length * std::floor(value / length); }
}  // namespace

std::array<double, 2> Solid::belt_size() const {
  for (const auto& part : parts_) if (part.collides) return {2.0 * part.a, 2.0 * part.b};
  return {};
}

void Solid::run_belt(const BeltConfig& belt, double time, double dt) {
  carried_ += belt.speed * dt;
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  const int joint = physics != nullptr && physics->model() != nullptr ? physics->joint(name + "/joint") : -1;
  if (joint < 0) return;
  physics->data()->qpos[physics->model()->jnt_qposadr[joint]] = -belt.speed * dt;  // 이 걸음 끝에 제자리
  physics->data()->qvel[physics->model()->jnt_dofadr[joint]] = belt.speed;
  if (belt.recycle && belt.speed != 0.0) send_back(belt.speed, time);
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

void Solid::send_back(double speed, double time) {
  const auto belt = srf_engine::msgs::Transform{{pose.x, pose.y, z}, {orientation[1], orientation[2], orientation[3], orientation[0]}};
  const auto [length, width] = belt_size();
  const mjModel& m = *world->physics()->model();
  const mjData& d = *world->physics()->data();
  const double way = speed > 0.0 ? 1.0 : -1.0, end = length / 2.0 - 0.12;
  for (const auto& object : world->objects()) {
    auto* solid = dynamic_cast<Solid*>(object.get());
    if (solid == nullptr || solid->is_static || solid->parent() != nullptr || solid->body.empty()) continue;
    auto at = srf_engine::math::apply(srf_engine::math::inverse(belt), srf_engine::msgs::Point{solid->pose.x, solid->pose.y, solid->z});
    if (at.x * way < end || std::abs(at.x) > length / 2.0 + 0.1 || std::abs(at.y) > width / 2.0 || at.z < -0.03 || at.z > 0.3) continue;
    const int id = world->physics()->body(solid->body);
    bool touched = false;
    for (int i = 0; i < d.ncon && !touched; ++i) {
      const auto& c = d.contact[i];
      for (int side = 0; side < 2; ++side) {
        const int mine = c.geom[side] >= 0 ? m.geom_bodyid[c.geom[side]] : c.flex[side] >= 0 ? m.flex_vertbodyid[m.flex_vertadr[c.flex[side]]] : -1;
        touched = touched || (mine >= 0 && m.body_rootid[mine] == id && c.geom[1 - side] >= 0 && m.geom_group[c.geom[1 - side]] == kRobotGroup);
      }
    }
    if (touched) touched_at_[solid->name] = time;
    if (const auto last = touched_at_.find(solid->name); last != touched_at_.end() && time - last->second < 0.5) continue;  // 살짝 닿은 것은 접촉이 한두 걸음씩 끊긴다
    at.x = -way * end;
    const auto to = srf_engine::math::apply(belt, at);
    if (std::any_of(world->objects().begin(), world->objects().end(), [&](const auto& other) { return other.get() != solid && !other->is_static && std::hypot(other->pose.x - to.x, other->pose.y - to.y, other->z - to.z) < 0.14; })) continue;
    world->physics()->place(solid->body, {to.x, to.y, to.z + 0.002, solid->orientation});
  }
}

std::shared_ptr<const Mesh> Solid::belt_now(const SolidPart& part) const {
  const double picture = part.surface.size;
  const int turns = std::max(1, static_cast<int>(std::ceil(picture / kTurn)));
  if (turns_.empty())
    for (int i = 0; i < turns; ++i) {
      auto turned = std::make_shared<Mesh>(*part.mesh);
      for (auto& uv : turned->uvs) uv[1] -= static_cast<float>(picture * i / turns);  // 그림의 세로가 도는 방향이다
      turns_.push_back(std::move(turned));
    }
  return turns_[static_cast<std::size_t>(wrap(carried_, picture) / picture * turns) % turns];
}

// 벨트를 이은 자리: 한 바퀴에 하나, 윗면을 지나갈 때만 보인다
void Solid::belt_seam(std::vector<RobotVisual>& out) const {
  const auto [length, width] = belt_size();
  const double flat = length - 2.0 * kDrum, round = 2.0 * flat + 2.0 * kPi * kDrum, at = wrap(carried_, round);
  if (at > flat) return;
  RobotVisual seam;
  seam.type = RobotVisualType::Box;
  seam.size = {0.03, width - 0.004, 0.001};
  seam.transform = srf_engine::math::compose(frame(), {{at - flat / 2.0, 0.0, 0.0005}, {0, 0, 0, 1}});
  seam.texture_size = 0.4, seam.gloss = 0.15, seam.roughness = 0.4;
  seam.color = {0.4, 0.4, 0.38};
  out.push_back(seam);
}

}  // namespace srf_simulator
