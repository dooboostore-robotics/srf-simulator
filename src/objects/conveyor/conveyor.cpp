#include "srf_simulator/objects/conveyor/conveyor.hpp"

#include <mujoco/mujoco.h>

#include "srf_engine/math.hpp"
#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/physics.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDrum = 0.05, kThick = 0.004;  // 드럼 반지름 · 벨트 두께
constexpr double kPicture = 0.4;                // 벨트 그림 한 장의 길이
constexpr int kTurns = 16;
const Color kBlack{0.1, 0.1, 0.11}, kSteel{0.62, 0.63, 0.65};

// 벨트 고리: 윗면이 z = 0, shift 만큼 앞으로 간 그림
std::shared_ptr<const Mesh> loop(double length, double width, double shift) {
  const double end = length / 2.0 - kDrum, r = kDrum - kThick / 2.0;
  std::vector<Vec3f> path{{0, 0, r}};
  for (int k = 0; k <= 10; ++k) path.push_back({end + r * std::sin(kPi * k / 10.0), 0, r * std::cos(kPi * k / 10.0)});
  for (int k = 0; k <= 10; ++k) path.push_back({-end - r * std::sin(kPi * k / 10.0), 0, -r * std::cos(kPi * k / 10.0)});
  path.push_back({0, 0, r});
  Mesh out = *sweep(path, rounded_rect_section(kThick / 2.0, width / 2.0, 0.001, 1), {0, 1, 0}, false);
  for (auto& p : out.positions) p[2] -= static_cast<float>(kDrum);
  for (auto& uv : out.uvs) uv[1] -= static_cast<float>(shift);
  return std::make_shared<const Mesh>(std::move(out));
}

std::array<double, 2> size_of(double length, double width, unsigned seed) {  // 틀과 벨트가 같이 쓴다
  Variation v(seed + 1000U);
  return {v.size(length, {2.0, 2.5, 3.0, 3.5, 4.0}), v.size(width, {0.4, 0.5, 0.6, 0.8})};
}

std::vector<SolidPart> belt_parts(double length, double width) {
  return {hidden(box(0, 0, length / 2.0, width / 2.0, -0.03, 0.03, kBlack))};
}
}  // namespace

Conveyor::Conveyor(double length, double width, double height, unsigned seed) : Solid(worn(make_parts(length, width, height, seed), seed, {4.0, 0.6, 1.5, 0.0, 0.04}), 0.0) {}

std::vector<SolidPart> Conveyor::make_parts(double length, double width, double height, unsigned seed) {
  const auto size = size_of(length, width, seed);
  length = size[0], width = size[1];
  Variation v(seed);
  const Color paints[] = {{0.09, 0.2, 0.36}, {0.12, 0.27, 0.18}, {0.48, 0.49, 0.5}, {0.66, 0.44, 0.05}};
  const Color paint = v.shade(paints[(seed + seed / 4U) % 4U], 0.07);  // 이어진 번호는 색이 다르다
  const int guard = static_cast<int>(seed % 3), legs = static_cast<int>(seed / 3 % 2);  // 가드: 철판 · 관 · 없음. 다리: 네모 관 + 가새 · 각관 + 낮은 가로대
  const double side = v.chance(0.5) ? 1.0 : -1.0, hl = length / 2.0, hw = width / 2.0, rail = hw + 0.03, axle = height - kDrum;
  const Surface coat{"metal_2", 0.8, 0.45, 1.0, 0.3}, bare{"brushed_metal", 0.3, 0.7}, plastic{"plastic_1", 0.3, 0.3};
  std::vector<SolidPart> parts;
  Pile frame, steel, black, rollers;
  const auto collide = [&](double x, double y, double hx, double hy, double z0, double z1) { parts.push_back(hidden(box(x, y, hx, hy, z0, z1 - z0, kBlack))); };

  // 옆 레일: ㄷ자 쇠 (판 + 위아래 날개) · 이음 볼트
  for (const double s : {-1.0, 1.0}) {
    frame.add(bar({-hl + 0.03, s * rail, axle}, {hl - 0.03, s * rail, axle}, 0.0025, 0.075, 0.001));
    for (const double dz : {-0.0725, 0.0725}) frame.add(bar({-hl + 0.03, s * (rail + 0.02), axle + dz}, {hl - 0.03, s * (rail + 0.02), axle + dz}, 0.02, 0.0025, 0.001));
    collide(0, s * (rail + 0.0175), hl - 0.03, 0.0225, axle - 0.075, axle + 0.075);
    const int bolts = std::max(2, static_cast<int>(length / 0.5));
    for (int i = 0; i < bolts; ++i) steel.add(bolt(0.007), -hl + 0.2 + (length - 0.4) * i / (bolts - 1), s * (rail + 0.0025), axle + 0.02, 0, 0, -s * kPi / 2.0);
    for (const double end : {-1.0, 1.0}) {  // 드럼 축받이: 네모 베어링 + 당김 나사
      const double x = end * (hl - kDrum);
      black.add(rounded_box(0.045, 0.014, 0.045, 0.01, 1), x, s * (rail + 0.017), axle);
      steel.add(tube({{x, s * (rail + 0.01), axle}, {x, s * (rail + 0.045), axle}}, 0.0125, 14));
      steel.add(tube({{x - end * 0.17, s * (rail + 0.02), axle}, {x - end * 0.04, s * (rail + 0.02), axle}}, 0.005, 8));
      for (const double dx : {-0.032, 0.032}) for (const double dz : {-0.032, 0.032}) steel.add(bolt(0.005), x + dx, s * (rail + 0.031), axle + dz, 0, 0, -s * kPi / 2.0);
    }
  }
  // 드럼 둘 · 벨트 밑의 받침판 · 돌아오는 롤러
  for (const double end : {-1.0, 1.0}) rollers.add(tube({{end * (hl - kDrum), -rail, axle}, {end * (hl - kDrum), rail, axle}}, kDrum - kThick - 0.001, 28));
  frame.add(rounded_box(hl - 2.6 * kDrum, hw, 0.008, 0.002, 1), 0, 0, height - kThick - 0.012);
  for (double x = -hl + 0.5; x < hl - 0.3; x += 0.9) rollers.add(tube({{x, -rail, axle - kDrum - 0.022}, {x, rail, axle - kDrum - 0.022}}, 0.02, 16));

  // 다리: 1.5 m 를 넘지 않게
  const int stands = std::max(2, static_cast<int>(std::ceil((length - 0.6) / 1.5)) + 1);
  const double shoe = 0.07, under = axle - 0.075;
  for (int i = 0; i < stands; ++i) {
    const double x = (hl - 0.3) * (2.0 * i / (stands - 1) - 1.0);
    for (const double s : {-1.0, 1.0}) {
      const double y = s * (rail + 0.02);
      frame.add(bar({x, y, shoe}, {x, y, axle + 0.06}, legs == 0 ? 0.025 : 0.02, legs == 0 ? 0.025 : 0.04, 0.005));
      frame.add(rounded_box(0.045, 0.035, 0.004, 0.003, 1), x, y, shoe);
      black.add(foot(0.04, shoe), x, y, 0);
      for (const double z : {axle - 0.05, axle - 0.01}) steel.add(bolt(0.008), x, s * (rail + 0.045), z, 0, 0, -s * kPi / 2.0);
      collide(x, y, legs == 0 ? 0.025 : 0.04, legs == 0 ? 0.025 : 0.02, 0.0, under);
    }
    for (const double z : legs == 0 ? std::vector<double>{0.2, under - 0.05} : std::vector<double>{0.14}) {
      frame.add(bar({x, -rail, z}, {x, rail, z}, 0.02, 0.02, 0.004));
      collide(x, 0, 0.02, rail, z - 0.02, z + 0.02);
    }
    if (legs == 0 && i + 1 < stands) {  // 가새: 옆의 비스듬한 납작 쇠
      const double next = (hl - 0.3) * (2.0 * (i + 1) / (stands - 1) - 1.0), from = i % 2 == 0 ? 0.2 : under - 0.05, to = i % 2 == 0 ? under - 0.05 : 0.2;
      for (const double s : {-1.0, 1.0}) {
        const Vec3f a{x, s * (rail + 0.049), from}, b{next, s * (rail + 0.049), to};
        frame.add(bar(a, b, 0.003, 0.016, 0.001));
        parts.push_back(hidden_rod(a, b, 0.012, kBlack));
        for (const auto& p : {a, b}) steel.add(bolt(0.007), p[0], s * (rail + 0.052), p[2], 0, 0, -s * kPi / 2.0);
      }
    }
  }
  // 옆 가드: 안으로 기운 철판 · 관 두 줄 · 없음
  if (guard != 2) {
    const double up = v.uniform(0.08, 0.14);
    for (const double s : {-1.0, 1.0}) {
      if (guard == 0) frame.add(sweep({{-hl + 0.1, s * (hw + 0.012), height + 0.005 + up / 2.0}, {hl - 0.1, s * (hw + 0.012), height + 0.005 + up / 2.0}}, rounded_rect_section(0.0015, up / 2.0, 0.001, 1)));
      else for (const double z : {0.45 * up, up}) steel.add(tube({{-hl + 0.1, s * (hw + 0.012), height + z}, {hl - 0.1, s * (hw + 0.012), height + z}}, 0.0075, 10));
      const int posts = std::max(2, static_cast<int>(length / 0.7));
      for (int i = 0; i < posts; ++i) frame.add(bar({-hl + 0.15 + (length - 0.3) * i / (posts - 1), s * (rail + 0.004), axle}, {-hl + 0.15 + (length - 0.3) * i / (posts - 1), s * (rail + 0.004), height + up}, 0.003, 0.012, 0.001));
      collide(0, s * (hw + 0.012), hl - 0.1, 0.008, height + 0.005, height + 0.005 + up);
    }
  }
  // 모터: 끝 드럼 옆에 매달린 감속기 + 핀이 있는 몸통 + 단자함
  {
    const double x = hl - 0.24, y = side * (rail + 0.12), z = under - 0.09;
    Pile motor;
    motor.add(rounded_box(0.06, 0.055, 0.065, 0.012, 1), hl - 0.1, y, z);
    motor.add(lathe({{0.0, 0.0}, {0.058, 0.0}, {0.06, 0.004}, {0.06, 0.2}, {0.052, 0.225}, {0.0, 0.228}}, 24), hl - 0.16, y, z, 0, -kPi / 2.0);
    for (int k = 0; k < 14; ++k) {
      const double a = 2.0 * kPi * k / 14.0;
      motor.add(grid_box(0.085, 0.002, 0.006, 1.0), x - 0.02, y - 0.063 * std::sin(a), z + 0.063 * std::cos(a), 0, 0, a);
    }
    motor.add(rounded_box(0.04, 0.035, 0.022, 0.006, 1), x - 0.02, y, z + 0.085);
    parts.push_back(motor.part(v.shade({0.18, 0.27, 0.33}, 0.1), coat));
    frame.add(rounded_box(0.09, 0.05, 0.004, 0.002, 1), hl - 0.12, side * (rail + 0.09), under - 0.012);
    steel.add(tube({{hl - 0.1, side * rail, z}, {hl - 0.1, y, z}}, 0.014, 12));
    black.add(rounded_box(0.1, 0.012, 0.075, 0.01, 1), hl - 0.08, side * (rail + 0.055), (axle + z) / 2.0);  // 사슬 덮개
    black.add(tube(bezier({x - 0.06, y, z + 0.085}, {x - 0.2, y, z + 0.1}, {x - 0.2, side * (rail + 0.05), under}, {x - 0.36, side * (rail + 0.03), under - 0.006}, 10), 0.006, 8));
    collide(hl - 0.21, y, 0.18, 0.065, z - 0.068, z + 0.107);
  }
  // 비상 정지 단추함: 노란 상자 + 빨간 버섯 단추. 모터 쪽 레일
  {
    const double x = -hl + 0.45, y = side * (rail + 0.075);
    parts.push_back(mesh_part(rounded_box(0.036, 0.032, 0.036, 0.006, 1), x, y, axle, {0.7, 0.54, 0.05}).with(plastic));
    Pile knob;
    knob.add(lathe({{0.012, 0.0}, {0.012, 0.012}, {0.02, 0.014}, {0.021, 0.022}, {0.016, 0.029}, {0.0, 0.031}}, 20), x, y + side * 0.032, axle, 0, 0, -side * kPi / 2.0);
    parts.push_back(knob.part({0.78, 0.07, 0.06}, {.texture = "", .gloss = 0.7, .roughness = 0.3}));
    collide(x, y, 0.036, 0.04, axle - 0.036, axle + 0.036);
  }
  for (const double s : {-1.0, 1.0}) scuffs(parts, v, 4 + static_cast<int>(3.0 * length), -hl + 0.12, hl - 0.12, axle - 0.06, axle + 0.05, s * (rail + 0.0031), {0.3, 0.29, 0.28});
  parts.push_back(frame.part(paint, coat));
  parts.push_back(steel.part(kSteel, bare).metal());
  parts.push_back(rollers.part({0.7, 0.71, 0.73}, bare).metal());
  parts.push_back(black.part(kBlack, plastic));
  return parts;
}

ConveyorBelt::ConveyorBelt(double length, double width, double belt_speed, bool recycle, unsigned seed) : ConveyorBelt(size_of(length, width, seed), belt_speed, recycle) {}

ConveyorBelt::ConveyorBelt(std::array<double, 2> size, double belt_speed, bool recycle) : Solid(belt_parts(size[0], size[1]), 6.0 * size[0] * size[1]), speed(belt_speed), length_(size[0]), width_(size[1]), recycle_(recycle) {
  contact_shadow_ = ContactShadow::None;
  for (int i = 0; i < kTurns; ++i) turns_.push_back(loop(length_, width_, kPicture * i / kTurns));
}

void ConveyorBelt::tick(double time, double dt) {
  Solid::tick(time, dt);
  travel_ += speed * dt;
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  const int joint = physics != nullptr && physics->model() != nullptr ? physics->joint(name + "/joint") : -1;
  if (joint < 0) return;
  physics->data()->qpos[physics->model()->jnt_qposadr[joint]] = -speed * dt;  // 이 걸음 끝에 제자리
  physics->data()->qvel[physics->model()->jnt_dofadr[joint]] = speed;
  if (recycle_ && speed != 0.0) send_back(time);
}

void ConveyorBelt::send_back(double time) {
  const auto belt = srf_engine::msgs::Transform{{pose.x, pose.y, z}, {orientation[1], orientation[2], orientation[3], orientation[0]}};
  const mjModel& m = *world->physics()->model();
  const mjData& d = *world->physics()->data();
  const double way = speed > 0.0 ? 1.0 : -1.0, end = length_ / 2.0 - 0.12;
  for (const auto& object : world->objects()) {
    auto* solid = dynamic_cast<Solid*>(object.get());
    if (solid == nullptr || solid->is_static || solid->parent() != nullptr || solid->body.empty()) continue;
    auto at = srf_engine::math::apply(srf_engine::math::inverse(belt), srf_engine::msgs::Point{solid->pose.x, solid->pose.y, solid->z});
    if (at.x * way < end || std::abs(at.x) > length_ / 2.0 + 0.1 || std::abs(at.y) > width_ / 2.0 || at.z < -0.03 || at.z > 0.3) continue;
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

void ConveyorBelt::visuals(std::vector<RobotVisual>& out) const {
  const auto wrap = [](double value, double length) { return value - length * std::floor(value / length); };
  RobotVisual v;
  v.type = RobotVisualType::Mesh;
  v.transform.translation = {pose.x, pose.y, z};
  v.transform.rotation = {orientation[1], orientation[2], orientation[3], orientation[0]};
  v.color = {0.75, 0.75, 0.72};
  v.texture = texture_path("rubber");
  v.texture_size = kPicture, v.gloss = 0.15;
  v.mesh = turns_[static_cast<std::size_t>(wrap(travel_, kPicture) / kPicture * kTurns) % kTurns];
  out.push_back(v);
  // 벨트를 이은 자리: 한 바퀴에 하나, 윗면을 지나갈 때만 보인다
  const double flat = length_ - 2.0 * kDrum, round = 2.0 * flat + 2.0 * kPi * kDrum, at = wrap(travel_, round);
  if (at > flat) return;
  RobotVisual seam = v;
  seam.type = RobotVisualType::Box, seam.mesh = nullptr;
  seam.size = {0.03, width_ - 0.004, 0.001};
  const double x = at - flat / 2.0, c = 1.0 - 2.0 * (orientation[2] * orientation[2] + orientation[3] * orientation[3]), s = 2.0 * (orientation[1] * orientation[2] + orientation[0] * orientation[3]), d = 2.0 * (orientation[1] * orientation[3] - orientation[0] * orientation[2]);
  seam.transform.translation = {pose.x + c * x, pose.y + s * x, z + d * x + 0.0005};
  seam.texture.clear(), seam.roughness = 0.4;
  seam.color = {0.4, 0.4, 0.38};
  out.push_back(seam);
}

}  // namespace srf_simulator
