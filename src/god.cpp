#include "srf_simulator/god.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

namespace {
using Vec = std::array<double, 3>;
using Quat = std::array<double, 4>;

Vec operator+(const Vec& a, const Vec& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec operator-(const Vec& a, const Vec& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec operator*(const Vec& a, double k) { return {a[0] * k, a[1] * k, a[2] * k}; }
double dot(const Vec& a, const Vec& b) { return mju_dot3(a.data(), b.data()); }
double length(const Vec& a) { return std::sqrt(dot(a, a)); }
Vec unit(const Vec& a) { return a * (1.0 / std::max(length(a), 1e-9)); }
Vec cross(const Vec& a, const Vec& b) {
  Vec out;
  mju_cross(out.data(), a.data(), b.data());
  return out;
}
Vec turned(const Vec& v, const Quat& q) {
  Vec out;
  mju_rotVecQuat(out.data(), v.data(), q.data());
  return out;
}
Quat times(const Quat& a, const Quat& b) {
  Quat out;
  mju_mulQuat(out.data(), a.data(), b.data());
  return out;
}
Quat inverse(const Quat& q) { return {q[0], -q[1], -q[2], -q[3]}; }
Vec read(const mjtNum* from) { return {from[0], from[1], from[2]}; }

constexpr const char* kTool = "god_tool";
constexpr std::array<const char*, 3> kSlides{"god_x", "god_y", "god_z"};
constexpr double kGap = 0.03;     // 가리킬 때 면에서 띄운 거리
constexpr int kBeads = 160;
constexpr double kBeadRadius = 0.01, kBeadLife = 2.0;  // 물방울: 4 g. 160 개가 2 초씩 = 1 초에 80 개
constexpr double kWindUp = 0.1;   // 치려고 젖히는 시간 (s)

// 부딪히는 모양 (손바닥 가운데가 원점, +x 손끝, +z 손등): 손바닥 · 손가락 · 망치 머리
struct Shape {
  int type;
  Vec size, at;
};
const std::array<Shape, 3> kShapes{{{mjGEOM_BOX, {0.045, 0.042, 0.014}, {0.0, 0.0, 0.014}},
                                    {mjGEOM_BOX, {0.040, 0.038, 0.009}, {0.085, 0.0, 0.010}},
                                    {mjGEOM_CYLINDER, {0.035, 0.055, 0.0}, {0.0, 0.0, 0.055}}}};
}  // namespace

God::God(std::shared_ptr<GodLink> link) : link_(std::move(link)) {
  is_static = true;  // 집거나 옮기는 물건이 아니다
  sides = 0;
}

void God::attach(Physics& physics) {
  mjSpec* spec = physics.spec();
  mjsBody* slide = mjs_addBody(physics.world_body(), nullptr);
  mjs_setString(slide->name, "god");
  slide->gravcomp = 1.0, slide->explicitinertial = 1, slide->mass = 0.01;
  std::fill_n(slide->inertia, 3, 1e-4), std::fill_n(slide->ipos, 3, 0.0);
  for (int k = 0; k < 3; ++k) {
    mjsJoint* joint = mjs_addJoint(slide, nullptr);
    mjs_setString(joint->name, kSlides[static_cast<std::size_t>(k)]);
    joint->type = mjJNT_SLIDE;
    for (int i = 0; i < 3; ++i) joint->axis[i] = i == k;
    mjsActuator* motor = mjs_addActuator(spec, nullptr);
    mjs_setString(motor->name, kSlides[static_cast<std::size_t>(k)]);
    mjs_setString(motor->target, kSlides[static_cast<std::size_t>(k)]);
    motor->trntype = mjTRN_JOINT, motor->gaintype = mjGAIN_FIXED, motor->biastype = mjBIAS_AFFINE;
    motor->gainprm[0] = 0.0, motor->forcelimited = 1, motor->forcerange[0] = -1.0, motor->forcerange[1] = 1.0;
  }
  // 방향은 안쪽 몸의 붙은 각 (body_quat) 으로 돌린다: 관절이 아니라서 닿아도 손목이 안 꺾인다
  mjsBody* tool = mjs_addBody(slide, nullptr);
  mjs_setString(tool->name, kTool);
  tool->gravcomp = 1.0, tool->explicitinertial = 1, tool->mass = 1.0;
  std::fill_n(tool->inertia, 3, 2e-3), std::fill_n(tool->ipos, 3, 0.0);
  for (const auto& shape : kShapes) {
    mjsGeom* geom = mjs_addGeom(tool, nullptr);
    geom->type = static_cast<mjtGeom>(shape.type);
    for (int i = 0; i < 3; ++i) geom->size[i] = shape.size[static_cast<std::size_t>(i)], geom->pos[i] = shape.at[static_cast<std::size_t>(i)];
    geom->contype = geom->conaffinity = 0, geom->group = kCollisionGroup;  // apply 가 켠다
    geom->condim = 4;
  }
  for (const auto type : {mjEQ_WELD, mjEQ_CONNECT}) {  // 집은 것은 도는 중에 정한다 (hold)
    mjsEquality* grip = mjs_addEquality(spec, nullptr);
    mjs_setString(grip->name, type == mjEQ_WELD ? "god_weld" : "god_connect");
    mjs_setString(grip->name1, kTool), mjs_setString(grip->name2, "world");
    grip->type = type, grip->objtype = mjOBJ_BODY, grip->active = 0;
  }
  physics.changed();
  attached_ = true;
}

void God::detach(Physics& physics) {
  if (!attached_) return;
  mjSpec* spec = physics.spec();
  for (const char* name : {"god_weld", "god_connect"}) if (auto* grip = mjs_findElement(spec, mjOBJ_EQUALITY, name)) mjs_delete(grip);
  for (const char* name : kSlides) if (auto* motor = mjs_findElement(spec, mjOBJ_ACTUATOR, name)) mjs_delete(motor);
  if (auto* body = mjs_findBody(spec, "god")) mjs_detachBody(spec, body);
  physics.changed();  // 흔들던 중력 · 바람은 새 모델에 안 따라간다
  for (std::size_t i = 0; i < beads_.size(); ++i) if (auto* bead = mjs_findBody(spec, ("god_bead_" + std::to_string(i)).c_str())) mjs_detachBody(spec, bead);
  beads_.clear();
  attached_ = false;
}

void God::add_water(Physics& physics) {
  beads_.resize(kBeads);
  for (std::size_t i = 0; i < beads_.size(); ++i) {
    const std::string name = "god_bead_" + std::to_string(i);
    mjsBody* body = mjs_addBody(physics.world_body(), nullptr);
    mjs_setString(body->name, name.c_str());
    mjsJoint* joint = mjs_addJoint(body, nullptr);
    joint->type = mjJNT_FREE, joint->align = 0;
    mjs_setString(joint->name, name.c_str());
    mjsGeom* geom = mjs_addGeom(body, nullptr);
    geom->type = mjGEOM_SPHERE, geom->size[0] = kBeadRadius, geom->mass = 0.004;
    geom->contype = geom->conaffinity = 0, geom->group = kCollisionGroup, geom->condim = 1;
  }
  physics.changed();
}

void God::pour(Physics& physics, double dt) {
  mjModel* model = physics.model();
  mjData* data = physics.data();
  const bool rain = input_.tool == GodInput::Tool::Rain;
  if ((rain || input_.tool == GodInput::Tool::Water) && input_.push && on_surface_ && mode_ == Mode::Hover) owed_ += dt * kBeads / kBeadLife;
  const int first = physics.body("god_bead_0");
  if (first < 0) return;
  for (std::size_t i = 0; i < beads_.size(); ++i) {
    Bead& bead = beads_[i];
    const int body = physics.body("god_bead_" + std::to_string(i)), geom = model->body_geomadr[body], joint = model->body_jntadr[body];
    mjtNum *at = data->qpos + model->jnt_qposadr[joint], *speed = data->qvel + model->jnt_dofadr[joint];
    if (bead.age >= 0.0 && (bead.age += dt) > kBeadLife) bead.age = -1.0;
    if (bead.age < 0.0 && owed_ >= 1.0) {
      owed_ -= 1.0, bead.age = 0.0;
      // 황금비로 고르게 흩는다: 비는 커서 둘레 2 m 에, 붓기는 한 줄기로
      const double n = static_cast<double>(next_bead_++), u = std::fmod(n * 0.6180339887, 1.0) - 0.5, v = std::fmod(n * 0.7548776662, 1.0) - 0.5, wide = rain ? 2.0 * scale_ : 0.03;
      at[0] = hit_[0] + u * wide, at[1] = hit_[1] + v * wide, at[2] = hit_[2] + (rain ? 2.0 + 0.5 * u : 0.45);
      mju_zero(speed, 6);
      speed[2] = rain ? -3.0 : -0.5;
    }
    const bool alive = bead.age >= 0.0;
    if (!alive) at[0] = at[1] = 0.0, at[2] = -10.0, mju_zero(speed, 6);
    model->geom_contype[geom] = model->body_contype[body] = alive ? kEnvironmentContype : 0;
    model->geom_conaffinity[geom] = model->body_conaffinity[body] = alive ? kEnvironmentConaffinity : 0;
    model->geom_group[geom] = alive ? kEnvironmentGroup : kCollisionGroup;
  }
  owed_ = std::min(owed_, 4.0);
}

void God::point(Physics& physics) {
  const mjModel* model = physics.model();
  const mjData* data = physics.data();
  const int self = physics.body(kTool);
  const unsigned char groups[mjNGROUP] = {1, 1, 1, 0, 0, 0};
  int geom = -1;
  const int bead = physics.body("god_bead_0"), beads = bead + static_cast<int>(beads_.size());
  const auto cast = [&](const Vec& way) {  // 떨어지는 물방울은 지나친다
    double gone = 0.0;
    for (int i = 0; i < 10; ++i) {
      const Vec from = input_.eye + way * gone;
      const double d = mj_ray(model, data, from.data(), way.data(), groups, 1, self, &geom);
      if (d < 0.0) return d;
      const int body = model->geom_bodyid[geom];
      if (bead < 0 || body < bead || body >= beads) return gone + d;
      gone += d + 2.5 * kBeadRadius;
    }
    return -1.0;
  };
  const double distance = input_.present ? cast(input_.look) : -1.0;
  on_surface_ = distance >= 0.0 && distance < 60.0;
  movable_ = on_surface_ && model->body_weldid[model->geom_bodyid[geom]] != 0;
  if (!on_surface_) return;
  hit_ = input_.eye + input_.look * distance;
  scale_ = std::clamp(distance / 2.5, 0.3, 8.0);
  // 면의 방향: 3 mm 옆의 두 광선이 닿은 점으로. 모서리에 걸려 다른 것에 닿으면 반대쪽으로
  const int first = geom;
  const Vec side = unit(cross(input_.look, std::abs(input_.look[2]) < 0.9 ? Vec{0, 0, 1} : Vec{1, 0, 0})), up = cross(side, input_.look);
  const auto near = [&](const Vec& to) -> std::optional<Vec> {
    for (const double sign : {1.0, -1.0}) {
      const Vec way = unit(input_.look + to * (sign * 0.003 / std::max(distance, 0.05)));
      const double d = cast(way);
      if (d >= 0.0 && geom == first && std::abs(d - distance) < 0.05) return (input_.eye + way * d - hit_) * sign;
    }
    return std::nullopt;
  };
  const auto a = near(side), b = near(up);
  Vec normal = a && b ? unit(cross(*a, *b)) : input_.look * -1.0;
  if (dot(normal, input_.look) > 0.0) normal = normal * -1.0;
  normal_ = unit(normal_ * 0.5 + normal * 0.5);
  if (dot(normal_, normal) < 0.5) normal_ = normal;  // 다른 면으로 넘어갔다
}

void God::put(Physics& physics, const Vec& at, const Vec& velocity) {
  for (std::size_t k = 0; k < 3; ++k) {
    const int joint = physics.joint(kSlides[k]);
    physics.data()->qpos[physics.model()->jnt_qposadr[joint]] = at[k];
    physics.data()->qvel[physics.model()->jnt_dofadr[joint]] = velocity[k];
  }
  at_ = at;
}

void God::apply(Physics& physics, bool collide, double kp, double kv, double limit, const Vec& want) {
  mjModel* model = physics.model();
  mjData* data = physics.data();
  const int body = physics.body(kTool);
  const Quat tilt{std::cos(tilt_ / 2.0), 0.0, -std::sin(tilt_ / 2.0), 0.0};
  const Quat turn = times(turn_, tilt);
  for (int k = 0; k < 4; ++k) model->body_quat[4 * body + k] = turn[static_cast<std::size_t>(k)];
  double reach = 0.0;
  for (int i = 0; i < model->body_geomnum[body]; ++i) {
    const int geom = model->body_geomadr[body] + i;
    const auto& shape = kShapes[static_cast<std::size_t>(i)];
    const bool shown = input_.present && (mode_ == Mode::Grab || input_.tool == GodInput::Tool::Hand || input_.tool == GodInput::Tool::Quake ? i < 2 : input_.tool == GodInput::Tool::Hammer && i == 2);
    model->geom_contype[geom] = shown && collide ? kRobotContype : 0;   // 로봇처럼: 무른 것의 껍질이 눌린다
    model->geom_conaffinity[geom] = shown && collide ? 3 : 0;           // 로봇과도 부딪힌다
    model->geom_group[geom] = shown ? kEnvironmentGroup : kCollisionGroup;  // 라이다도 손을 본다
    model->geom_sameframe[geom] = mjSAMEFRAME_NONE;
    for (int k = 0; k < 3; ++k) {
      model->geom_size[3 * geom + k] = shape.size[static_cast<std::size_t>(k)] * scale_;
      model->geom_pos[3 * geom + k] = shape.at[static_cast<std::size_t>(k)] * scale_;
      model->geom_aabb[6 * geom + 3 + k] = (shape.type == mjGEOM_BOX ? shape.size[static_cast<std::size_t>(k)] : k < 2 ? shape.size[0] : shape.size[1]) * scale_;
    }
    model->geom_rbound[geom] = length(read(model->geom_aabb + 6 * geom + 3));
    reach = std::max(reach, length(read(model->geom_pos + 3 * geom)) + model->geom_rbound[geom]);
  }
  for (int i = 0; i < model->body_bvhnum[body]; ++i)  // 크기를 바꿨으니 몸의 상자 나무도: 넉넉한 상자 하나로
    for (int k = 0; k < 6; ++k) model->bvh_aabb[6 * (model->body_bvhadr[body] + i) + k] = k < 3 ? 0.0 : reach;
  model->body_contype[body] = collide ? kRobotContype : 0, model->body_conaffinity[body] = collide ? 3 : 0;
  for (std::size_t k = 0; k < 3; ++k) {
    const int motor = physics.actuator(kSlides[k]);
    model->actuator_gainprm[mjNGAIN * motor] = kp;
    model->actuator_biasprm[mjNBIAS * motor + 1] = -kp, model->actuator_biasprm[mjNBIAS * motor + 2] = -kv;
    model->actuator_forcerange[2 * motor] = -limit, model->actuator_forcerange[2 * motor + 1] = limit;
    data->ctrl[motor] = want[k];
  }
  for (const char* name : {"god_weld", "god_connect"}) data->eq_active[mj_name2id(model, mjOBJ_EQUALITY, name)] = 0;
}

void God::grab(Physics& physics) {
  const mjModel* model = physics.model();
  const mjData* data = physics.data();
  const unsigned char groups[mjNGROUP] = {1, 1, 1, 0, 0, 0};
  int geom = -1;
  if (!on_surface_ || mj_ray(model, data, input_.eye.data(), input_.look.data(), groups, 1, physics.body(kTool), &geom) < 0.0) return;
  const int body = model->body_weldid[model->geom_bodyid[geom]];
  const char* name = mj_id2name(model, mjOBJ_BODY, body);
  if (body == 0 || name == nullptr) return;  // 고정된 것은 못 집는다
  held_body_ = name;
  welded_ = model->body_jntnum[body] > 0 && model->jnt_type[model->body_jntadr[body]] == mjJNT_FREE;
  held_mass_ = model->body_subtreemass[body];
  const Vec offset = hit_ - read(data->xpos + 3 * body);
  const Quat pose{data->xquat[4 * body], data->xquat[4 * body + 1], data->xquat[4 * body + 2], data->xquat[4 * body + 3]};
  if (welded_) {  // 손에서 본 물건의 자리와 방향
    const Vec from = turned(offset * -1.0, inverse(turn_));
    const Quat way = times(inverse(turn_), pose);
    grip_ = {0.0, 0.0, 0.0, from[0], from[1], from[2], way[0], way[1], way[2], way[3]};
  } else {  // 손의 원점 = 물건 위의 잡은 점
    const Vec on = turned(offset, inverse(pose));
    grip_ = {0.0, 0.0, 0.0, on[0], on[1], on[2], 0.0, 0.0, 0.0, 0.0};
  }
  mode_ = Mode::Grab, clock_ = 0.0, start_ = hit_, lift_from_ = input_.lift;
  plane_ = std::abs(input_.look[2]) > 0.25 ? Vec{0.0, 0.0, 1.0} : unit({input_.look[0], input_.look[1], 0.0});  // 내려다보면 바닥 위로, 옆에서 보면 화면을 따라
  put(physics, hit_, {});
}

void God::hold(Physics& physics, double dt) {
  (void)dt;
  mjModel* model = physics.model();
  const int body = physics.body(held_body_);
  if (body < 0) {  // 집은 것이 치워졌다
    mode_ = Mode::Hover;
    return;
  }
  Vec want = start_;
  if (const double facing = dot(input_.look, plane_), t = std::abs(facing) > 0.05 ? dot(start_ - input_.eye, plane_) / facing : -1.0; t > 0.0 && t < 40.0) want = input_.eye + input_.look * t;
  want[2] += input_.lift - lift_from_ + (welded_ && plane_[2] > 0.5 ? std::min(0.15, 0.5 * clock_) : 0.0);  // 떠 있는 것은 살짝 든다: 바닥에 안 끌리게
  const double mass = 1.0 + held_mass_;
  apply(physics, false, 900.0 * mass, 60.0 * mass, 10.0 * input_.strength, want);
  const int grip = mj_name2id(model, mjOBJ_EQUALITY, welded_ ? "god_weld" : "god_connect");
  model->eq_obj2id[grip] = body;
  std::copy(grip_.begin(), grip_.end(), model->eq_data + mjNEQDATA * grip);
  model->eq_data[mjNEQDATA * grip + 10] = 1.0;  // 방향도 잡는 세기 (weld)
  physics.data()->eq_active[grip] = 1;
}

// 바람: 손끝에서 나가는 원뿔 안의 것을, 앞을 가리는 것이 없으면 드러난 넓이만큼 민다
void God::blow(Physics& physics) {
  const mjModel* model = physics.model();
  mjData* data = physics.data();
  if (blowing_) mju_zero(data->xfrc_applied, 6 * model->nbody);  // 다른 곳은 이 칸을 안 쓴다
  blowing_ = input_.tool == GodInput::Tool::Wind && input_.push && on_surface_ && mode_ == Mode::Hover;
  if (!blowing_) return;
  const Vec axis = turned({1.0, 0.0, 0.0}, turn_);
  const unsigned char groups[mjNGROUP] = {1, 1, 1, 0, 0, 0};
  for (int geom = 0; geom < model->ngeom; ++geom) {
    const int body = model->geom_bodyid[geom], whole = model->body_weldid[body];
    if (whole == 0 || body == physics.body(kTool) || model->geom_contype[geom] == 0) continue;
    const Vec to = read(data->geom_xpos + 3 * geom) - at_;
    const double along = dot(to, axis), out = length(to - axis * along), wide = (0.15 + 0.35 * along / scale_) * scale_;
    if (along <= 0.0 || along > 3.0 * scale_ || out >= wide) continue;
    int first = -1;
    const Vec way = unit(to);
    if (mj_ray(model, data, at_.data(), way.data(), groups, 1, physics.body(kTool), &first) < 0.0 || first < 0 || model->body_weldid[model->geom_bodyid[first]] != whole) continue;
    const mjtNum *half = model->geom_aabb + 6 * geom + 3, *frame = data->geom_xmat + 9 * geom;  // 싸는 상자를 바람 쪽에서 본 넓이
    double area = 0.0;
    for (int k = 0; k < 3; ++k) area += 4.0 * std::abs(axis[0] * frame[k] + axis[1] * frame[3 + k] + axis[2] * frame[6 + k]) * half[(k + 1) % 3] * half[(k + 2) % 3];
    const double far = along / scale_;
    // 바람보다 빨리 가는 것은 밀지 않는다: 압력 = ½ · 1.2 kg/m³ · (바람 - 물건)²
    const double pressure = input_.strength / 0.1 * (1.0 - out / wide) / (1.0 + far * far), wind = std::sqrt(pressure / 0.6);
    mjtNum moving[6];
    mj_objectVelocity(model, data, mjOBJ_BODY, body, moving, 0);
    const double left = std::clamp(1.0 - dot(read(moving + 3), axis) / std::max(wind, 1e-9), 0.0, 1.0);
    const Vec force = axis * (pressure * area * left * left);
    const Vec twist = cross(read(data->geom_xpos + 3 * geom) - read(data->xipos + 3 * body), force);
    for (std::size_t k = 0; k < 3; ++k) data->xfrc_applied[6 * body + static_cast<int>(k)] += force[k], data->xfrc_applied[6 * body + 3 + static_cast<int>(k)] += twist[k];
  }
}

void God::drop() {
  if (!input_.object || !on_surface_) return;
  ObjectConfig one = *input_.object;
  const std::string base = one.name.empty() ? "dropped" : one.name;
  do one.name = base + "_" + std::to_string(++dropped_); while (world->find(one.name) != nullptr);
  one.pose = {hit_[0], hit_[1], hit_[2] + (one.body_type == BodyType::Dynamic ? 0.5 : 0.0)};
  world->add(one);
}

void God::tick(double time, double dt) {
  if (world == nullptr || world->physics() == nullptr) return;  // 3D 물리가 없는 월드에는 끼어들 것이 없다
  Physics& physics = *world->physics();
  if (!attached_) return attach(physics);
  if (physics.body(kTool) < 0) return;  // 아직 모델에 없다
  {
    std::lock_guard<std::mutex> lock(link_->mutex);
    input_ = link_->input;
  }
  using Tool = GodInput::Tool;
  time_ = time, clock_ += dt;
  const auto ease = [dt](double tau) { return 1.0 - std::exp(-dt / tau); };
  const bool struck = input_.strikes > strikes_, solid = input_.tool == Tool::Hand || input_.tool == Tool::Hammer;
  strikes_ = input_.strikes;
  if (mode_ == Mode::Hover) point(physics);
  blow(physics);
  if (beads_.empty() && (input_.tool == Tool::Water || input_.tool == Tool::Rain)) return add_water(physics);
  if (!beads_.empty()) pour(physics, dt);
  const double shake = input_.tool == Tool::Quake && input_.push && mode_ == Mode::Hover ? 0.1 * input_.strength : 0.0;
  physics.model()->opt.gravity[0] = shake * std::sin(2.0 * M_PI * 1.7 * time), physics.model()->opt.gravity[1] = shake * std::sin(2.0 * M_PI * 2.3 * time);  // 땅이 흔들리는 것 = 땅에서 보면 중력이 옆으로 흔들리는 것

  const double bend = mode_ == Mode::Grab ? 1.0 : input_.tool == Tool::Quake ? 1.5 : mode_ == Mode::Hover ? 0.25 : 0.0;
  curl_ += (bend - curl_) * ease(0.05);

  if (mode_ == Mode::Hover) {
    if (input_.grab) grab(physics);
    else if (struck && input_.tool == Tool::Drop) drop();
    else if (solid && on_surface_ && (struck || input_.push)) mode_ = struck ? Mode::Strike : Mode::Press, clock_ = 0.0, start_ = hit_, plane_ = normal_;
    if (mode_ == Mode::Press) put(physics, hit_ + normal_ * 0.005, {});
  }
  const double blow_speed = input_.strength * 0.1 * (input_.tool == Tool::Hammer ? 3.0 : 1.0);  // 1 kg 이 이 빠르기로
  switch (mode_) {
    case Mode::Hover: {
      if (!on_surface_) {  // 허공: 눈앞에 떠 있다
        hit_ = input_.eye + input_.look * (2.5 * scale_), normal_ = {0.0, 0.0, 1.0};
      }
      // 손끝은 보는 쪽, 손바닥은 면. 바람은 비스듬히 위에서 면을 향해 분다
      const Vec away = input_.look;
      const bool above = input_.tool == Tool::Water || input_.tool == Tool::Rain;  // 물동이 · 먹구름은 위에 떠 있다
      Vec to = above ? hit_ + Vec{0.0, 0.0, input_.tool == Tool::Rain ? 2.3 : 0.47} : hit_ + normal_ * (kGap * scale_), z = above ? Vec{0.0, 0.0, 1.0} : normal_;
      Vec x = away - z * dot(away, z);
      if (length(x) < 0.15) x = std::abs(z[2]) > 0.9 ? Vec{1.0, 0.0, 0.0} - z * z[0] : Vec{0.0, 0.0, 1.0} - z * z[2];
      if (input_.tool == Tool::Wind) {
        const Vec back = unit({away[0], away[1], away[2] * 0.3});
        const double apart = std::min(0.7 * scale_, 0.35 * length(hit_ - input_.eye));  // 가까이서 볼 때 눈앞을 가리지 않게
        to = hit_ - back * apart + Vec{0.0, 0.0, 0.3 * apart};
        x = hit_ + Vec{0.0, 0.0, 0.05} - to, z = Vec{0.0, 0.0, 1.0};
        z = z - unit(x) * dot(z, unit(x));
      }
      x = unit(x), z = unit(z);
      const Vec y = cross(z, x);
      const mjtNum axes[9] = {x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]};
      Quat want;
      mju_mat2Quat(want.data(), axes);
      const double k = ease(0.05), sign = turn_[0] * want[0] + turn_[1] * want[1] + turn_[2] * want[2] + turn_[3] * want[3] < 0.0 ? -1.0 : 1.0;
      for (std::size_t i = 0; i < 4; ++i) turn_[i] += (sign * want[i] - turn_[i]) * k;
      mju_normalize4(turn_.data());
      if (shake > 0.0) to = to + z * (0.05 * scale_ * std::abs(std::sin(2.0 * M_PI * 4.0 * time)));
      tilt_ += (0.0 - tilt_) * ease(0.04);
      const Vec gap = to - at_;
      put(physics, length(gap) > 20.0 ? to : at_ + gap * ease(0.03), {});  // 가리킬 때는 물리가 아니라 커서를 그대로 따라간다
      apply(physics, false, 0.0, 0.0, 1.0, at_);
      break;
    }
    case Mode::Press: {  // 면 쪽으로는 힘만, 면을 따라서는 커서로 (굴리기 · 문지르기)
      if (!input_.push || dot(at_ - start_, plane_) < -1.0) {
        mode_ = Mode::Hover;
        apply(physics, false, 0.0, 0.0, 1.0, at_);
        break;
      }
      Vec want = at_;
      if (const double facing = dot(input_.look, plane_), t = std::abs(facing) > 0.05 ? dot(start_ - input_.eye, plane_) / facing : -1.0; t > 0.0 && t < 40.0) want = input_.eye + input_.look * t;
      constexpr double kp = 3000.0;
      want = want + plane_ * (dot(at_ - want, plane_) - input_.strength / kp);
      apply(physics, true, kp, 110.0, std::max(10.0 * input_.strength, 20.0), want);
      break;
    }
    case Mode::Strike: {
      const double back = std::min(0.12 * scale_, 0.06 * blow_speed) + 0.01;  // 0.06 s 뒤에 닿는다
      tilt_ = 0.6 * std::clamp(clock_ < kWindUp ? clock_ / kWindUp : 1.0 - (clock_ - kWindUp) / 0.05, 0.0, 1.0);
      if (clock_ < kWindUp) {
        put(physics, start_ + plane_ * (std::min(kGap * scale_, back) + (back - std::min(kGap * scale_, back)) * clock_ / kWindUp), {});
        apply(physics, false, 0.0, 0.0, 1.0, at_);
      } else {
        if (clock_ - dt < kWindUp) put(physics, start_ + plane_ * back, plane_ * -blow_speed);
        apply(physics, true, 0.0, 0.0, 1.0, at_);
        if (clock_ > kWindUp + 0.2) mode_ = Mode::Hover;
      }
      break;
    }
    case Mode::Grab:
      if (input_.grab) hold(physics, dt);
      else mode_ = Mode::Hover;
      if (mode_ == Mode::Hover) apply(physics, false, 0.0, 0.0, 1.0, at_);  // 놓는다: 가던 빠르기로 날아간다
      break;
  }
}

void God::sync(const Physics& physics) {
  const mjModel* model = physics.model();
  const int body = physics.body(kTool);
  if (body < 0) return;
  const mjData* data = physics.data();
  at_ = read(data->xpos + 3 * body);
  for (std::size_t i = 0; i < beads_.size(); ++i) {
    const int bead = physics.body("god_bead_" + std::to_string(i));
    if (bead < 0) break;
    beads_[i].at = read(data->xpos + 3 * bead), beads_[i].velocity = read(data->qvel + model->jnt_dofadr[model->body_jntadr[bead]]);
  }
  double force = 0.0;
  for (int c = 0; c < data->ncon; ++c) {
    const mjContact& contact = data->contact[c];
    if (std::none_of(contact.geom, contact.geom + 2, [&](int geom) { return geom >= 0 && model->geom_bodyid[geom] == body; })) continue;
    mjtNum wrench[6];
    mj_contactForce(model, data, c, wrench);
    force += wrench[0];
  }
  std::lock_guard<std::mutex> lock(link_->mutex);
  GodState& state = link_->state;
  ++state.ticks;
  state.movable = movable_;
  state.force += 0.2 * (force - state.force);
  state.held = mode_ == Mode::Grab ? held_mass_ : 0.0;
  state.too_heavy = state.held > 0.0 && welded_ && held_mass_ * -model->opt.gravity[2] > 10.0 * input_.strength;
}

void God::visuals(std::vector<RobotVisual>& out) const {
  using Tool = GodInput::Tool;
  for (const Bead& bead : beads_) {  // 떨어지는 것은 빠른 만큼 길게
    if (bead.age < 0.0) continue;
    RobotVisual v;
    const double fast = length(bead.velocity);
    v.type = RobotVisualType::Capsule, v.radius = fast > 1.0 ? 0.5 * kBeadRadius : kBeadRadius, v.length = 2.0 * v.radius + 0.012 * fast, v.sides = 8;
    Quat q{1.0, 0.0, 0.0, 0.0};
    if (fast > 1e-6) mju_quatZ2Vec(q.data(), bead.velocity.data());
    v.transform = {{bead.at[0], bead.at[1], bead.at[2]}, {q[1], q[2], q[3], q[0]}};
    v.color = {0.55, 0.75, 0.95}, v.gloss = 1.4, v.opacity = 0.7;
    out.push_back(v);
  }
  if (!attached_ || !input_.present) return;
  const Tool tool = mode_ == Mode::Grab ? Tool::Hand : input_.tool;
  const Quat turn = times(turn_, {std::cos(tilt_ / 2.0), 0.0, -std::sin(tilt_ / 2.0), 0.0});
  const auto place = [&](const Vec& local) { return at_ + turned(local * scale_, turn); };
  const auto shape = [&](RobotVisualType type, const Vec& from, const Vec& to, double radius, const Vec& color) -> RobotVisual& {  // from → to 의 알약 · 원기둥 (공은 from 에)
    RobotVisual v;
    v.type = type, v.color = color, v.radius = radius * scale_, v.gloss = 0.25, v.sides = 20;
    const Vec a = place(from), b = place(to), middle = (a + b) * 0.5, along = b - a;
    Quat q{1.0, 0.0, 0.0, 0.0};
    if (length(along) > 1e-9) mju_quatZ2Vec(q.data(), along.data());
    v.length = length(along) + (type == RobotVisualType::Capsule ? 2.0 * v.radius : 0.0);
    v.transform = {{middle[0], middle[1], middle[2]}, {q[1], q[2], q[3], q[0]}};
    out.push_back(v);
    return out.back();
  };
  constexpr Vec kSkin{0.93, 0.74, 0.60}, kSleeve{0.96, 0.95, 0.90}, kGold{0.95, 0.76, 0.32};
  constexpr auto kPill = RobotVisualType::Capsule, kRod = RobotVisualType::Cylinder, kBall = RobotVisualType::Sphere;
  switch (tool) {
    case Tool::Hand:
    case Tool::Quake: {
      const auto finger = [&](Vec at, const Vec& ahead, const std::array<double, 3>& bones, double radius, double curl) {  // 마디마다 더 굽는다
        double angle = 0.0;
        const std::array<double, 3> bends{0.9 * curl, 1.2 * curl, 0.8 * curl};
        for (std::size_t i = 0; i < 3; ++i) {
          angle += bends[i];
          const Vec next = at + (ahead * std::cos(angle) + Vec{0.0, 0.0, -std::sin(angle)}) * bones[i];
          shape(kPill, at, next, radius * (1.0 - 0.07 * static_cast<double>(i)), kSkin);
          at = next;
        }
      };
      const std::array<double, 4> longs{0.93, 1.05, 1.0, 0.78};
      for (std::size_t i = 0; i < 4; ++i) {
        const double y = 0.031 - 0.0205 * static_cast<double>(i), spread = (y > 0.0 ? 0.10 : -0.10) * (i == 0 || i == 3 ? 1.4 : 0.4) * (1.0 - std::min(curl_, 1.0));
        shape(kPill, {-0.040, y * 0.72, 0.017}, {0.042, y, 0.014}, 0.0135, kSkin);
        finger({0.045, y, 0.013}, unit({1.0, spread, 0.0}), {0.040 * longs[i], 0.026 * longs[i], 0.019 * longs[i]}, 0.0092, curl_);
      }
      shape(kPill, {-0.038, 0.020, 0.013}, {-0.004, 0.044, 0.010}, 0.0145, kSkin);
      finger({-0.002, 0.047, 0.010}, unit({0.75, 0.65, 0.0}), {0.026, 0.024, 0.010}, 0.0098, 0.55 * curl_);
      for (const double y : {-0.010, 0.010}) shape(kPill, {-0.035, y, 0.017}, {-0.078, y * 0.8, 0.019}, 0.018, kSkin);
      shape(kRod, {-0.080, 0.0, 0.019}, {-0.088, 0.0, 0.019}, 0.036, kGold).metallic = 1.0;
      shape(kRod, {-0.088, 0.0, 0.019}, {-0.135, 0.0, 0.021}, 0.034, kSleeve);
      break;
    }
    case Tool::Hammer: {
      auto& head = shape(kRod, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.11}, 0.035, {0.62, 0.64, 0.68});
      head.metallic = 1.0, head.roughness = 0.35;
      shape(kRod, {0.0, 0.0, 0.012}, {0.0, 0.0, 0.022}, 0.0375, kGold).metallic = 1.0;
      shape(kPill, {0.030, 0.0, 0.055}, {-0.330, 0.0, 0.055}, 0.013, {0.55, 0.34, 0.18});
      break;
    }
    case Tool::Wind:
    case Tool::Rain: {
      const bool rain = tool == Tool::Rain;  // 먹구름
      const double size = rain ? 1.6 : 0.45;
      const std::array<std::array<double, 4>, 6> puffs{{{0, 0, 0, 0.075}, {-0.05, 0.075, 0.005, 0.058}, {-0.05, -0.075, 0.0, 0.062}, {-0.09, 0.02, 0.045, 0.062}, {-0.10, -0.03, -0.03, 0.055}, {-0.02, 0.0, 0.05, 0.05}}};
      for (const auto& p : puffs) {
        const Vec at{size * p[0], size * p[1], size * p[2]};
        shape(kBall, at, at, size * p[3], rain ? Vec{0.62, 0.66, 0.74} : Vec{0.96, 0.97, 1.0}).emission = 0.25;
      }
      if (!blowing_) break;
      for (int i = 0; i < 14; ++i) {  // 날아가는 결
        const double phase = std::fmod(time_ * 1.6 + i * 0.618, 1.0), along = 0.1 + 1.3 * phase, around = i * 2.4 + 3.0 * phase, wide = (0.03 + 0.28 * along) * (0.35 + 0.65 * std::fmod(i * 0.37, 1.0));
        auto& streak = shape(kPill, {along, wide * std::cos(around), wide * std::sin(around)}, {along + 0.13, wide * 1.06 * std::cos(around + 0.15), wide * 1.06 * std::sin(around + 0.15)}, 0.0035, {0.92, 0.96, 1.0});
        streak.opacity = 0.75 * (1.0 - phase), streak.emission = 0.4;
      }
      break;
    }
    case Tool::Water: {  // 물동이: 기울여 붓는다
      const double lean = input_.push ? 1.0 : 0.0;
      const Vec foot{-0.05 - 0.05 * lean, 0.0, 0.05 * lean}, brim{0.05 * lean, 0.0, 0.10 - 0.02 * lean};
      shape(kRod, foot, brim, 0.05, {0.35, 0.55, 0.80}).metallic = 0.6;
      shape(kRod, brim - (brim - foot) * 0.04, brim + (brim - foot) * 0.02, 0.053, kGold).metallic = 1.0;
      break;
    }
    case Tool::Drop:
      if (!input_.preview) break;
      for (RobotVisual v : *input_.preview) {  // 떨어질 물건이 흐리게 떠 있다
        const bool falls = input_.object && input_.object->body_type == BodyType::Dynamic;
        v.transform.translation.x += hit_[0], v.transform.translation.y += hit_[1], v.transform.translation.z += hit_[2] + (falls ? 0.5 : 0.0);
        v.opacity *= 0.6;
        out.push_back(std::move(v));
      }
      break;
  }
}

}  // namespace srf_simulator
