#include "srf_simulator/objects/door/door.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_engine/math.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/objects/solid/texture_path.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kLeaf = 0.04;    // 문짝 두께
constexpr double kHinge = 0.025;  // 경첩 축: 개구부 가장자리에서 안쪽 (문짝이 열려도 문틀 안으로 안 들어간다)
constexpr double kGap = 0.012;    // 외짝 문짝 자유 끝과 개구부 사이 틈
constexpr double kMid = 0.002;    // 쌍여닫이 두 짝 사이 틈 (가운데)
constexpr double kLift = 0.005;   // 문짝 밑 틈 (바닥 위)
constexpr double kOpenLimit = 1.7;
constexpr double kHandleX = 0.07;  // 손잡이: 자유 끝에서 안쪽 (문짝 기준 x)
const srf_engine::msgs::Quaternion kIdentity{0.0, 0.0, 0.0, 1.0};

srf_engine::msgs::Quaternion about_x(double angle) { return {std::sin(angle / 2.0), 0.0, 0.0, std::cos(angle / 2.0)}; }
}  // namespace

// 문 한 개의 고른 것 (seed 로 정한다 — 생성자 · make_parts 가 같은 값을 쓴다)
struct Door::Plan {
  Style style = Style::SwingLeft;
  int frame = 0;                // 0 평평한 문틀 · 1 몰딩 (면마다 얇은 띠) · 2 턱 (안쪽에 멈춤턱 자국)
  Surface frame_surface;
  Color frame_color{0.92, 0.92, 0.9};
  int finish = 0;               // 0 나무 · 1 흰 도장 · 2 철판
  Surface leaf_surface;
  Color leaf_color{0.95, 0.9, 0.85};
  bool panels = false;          // 4 패널 (문짝 면에 얇은 패널 자국)
  int handle = 0;               // 0 레버 · 1 세로 바 · 2 누름판 · 3 노브
  bool kick = false;            // 발판판 (아래 철판)
  int glass = 0;                // 0 없음 · 1 시야창 (작은 유리) · 2 전면 유리
  double rest_angle = 0.0;      // 쉬는 자리 열린 각 (rad) — 여닫이만
};

namespace {
Door::Plan plan_for(unsigned seed, double width) {
  Variation v(seed);
  Door::Plan p;
  p.style = static_cast<Door::Style>(v.pick(4));  // 미닫이 · 외짝 왼쪽 · 외짝 오른쪽 · 쌍여닫이
  if (width < 0.7 && p.style == Door::Style::Double) p.style = Door::Style::SwingLeft;  // 너무 좁으면 쌍짝은 못 한다
  p.frame = v.pick(3);
  p.finish = v.pick(3);
  if (p.finish == 0) {
    p.leaf_surface = {v.material("wood", {1, 2, 3, 4}), 0.8, 0.35};
    p.leaf_color = v.shade({0.95, 0.9, 0.85}, 0.05);
    p.frame_surface = {v.material("wood", {1, 2, 3, 4}), 0.8, 0.3};
    p.frame_color = v.shade({0.6, 0.45, 0.32}, 0.05);
  } else if (p.finish == 1) {
    // 흰 도장: 밝은 그림 (plastic_1) 만 쓴다 — plastic_2 는 거의 검은 그림이라 색을 곱하면 검게 나온다
    p.leaf_surface = {"plastic_1", 1.0, 0.4};
    p.leaf_color = v.shade({0.93, 0.93, 0.91}, 0.03);
    p.frame_surface = {"plastic_1", 0.4, 0.4};
    p.frame_color = {0.92, 0.92, 0.9};
  } else {
    p.leaf_surface = {v.material("metal", {1, 2, 3, 4}), 0.6, 0.85};
    p.leaf_color = v.shade({0.74, 0.76, 0.78}, 0.04);
    p.leaf_surface.metallic = p.leaf_surface.texture == "metal_1" ? 0.0 : 1.0;  // metal_1 은 녹슨 그림 (녹은 비금속)
    p.frame_surface = {.texture = "brushed_metal", .size = 0.4, .gloss = 0.7, .metallic = 1.0};
    p.frame_color = {0.78, 0.8, 0.82};
  }
  p.panels = v.chance(0.5);
  p.handle = v.pick(4);
  p.kick = v.chance(0.4);
  p.glass = v.pick(3);
  static const double kRest[] = {0.0, 0.0, 0.35, 0.8, 1.3};
  p.rest_angle = kRest[v.pick(5)];
  return p;
}

// 문짝 한 장의 자리 (경첩 · 길이)
std::vector<std::array<double, 4>> leaves_of(double width, Door::Style style) {  // {hinge_x, side, length, unused}
  const double w = width;
  switch (style) {
    case Door::Style::SwingLeft: return {{-w / 2.0 + kHinge, 1.0, w - kHinge - kGap, 0.0}};
    case Door::Style::SwingRight: return {{w / 2.0 - kHinge, -1.0, w - kHinge - kGap, 0.0}};
    case Door::Style::Double: {
      const double len = w / 2.0 - kHinge - kMid;
      return {{-w / 2.0 + kHinge, 1.0, len, 0.0}, {w / 2.0 - kHinge, -1.0, len, 0.0}};
    }
    case Door::Style::Sliding: break;
  }
  return {};
}
}  // namespace

std::vector<SolidPart> Door::make_parts(double width, double door_height, double wall_thickness, const Plan& plan) {
  const double t = wall_thickness;
  std::vector<SolidPart> parts;
  // 문틀: 양옆 기둥 · 위 인방 (벽 두께만큼, 문틀 테두리가 벽보다 조금 나온다)
  const auto jamb = [&](double x, double hx, double z0, double h, double hy) { parts.push_back(box(x, 0, hx, hy, z0, h, plan.frame_color).with(plan.frame_surface)); };
  jamb(-width / 2.0 - 0.03, 0.03, 0.0, door_height + 0.05, t / 2.0 + 0.01);
  jamb(width / 2.0 + 0.03, 0.03, 0.0, door_height + 0.05, t / 2.0 + 0.01);
  parts.push_back(box(0, 0, width / 2.0 + 0.06, t / 2.0 + 0.01, door_height, 0.05, plan.frame_color).with(plan.frame_surface));
  // 몰딩 · 턱: 칠 · 나무 면에 얇게 덧댄 띠 (몸은 없다 — 그리기만)
  if (plan.frame != 0) {
    for (const double side : {-1.0, 1.0}) {
      const double face = side * (t / 2.0 + 0.012);
      for (const double x : {-width / 2.0 - 0.03, width / 2.0 + 0.03}) {
        SolidPart strip = box(x, face, 0.012, 0.004, 0.02, door_height + 0.02, plan.frame == 1 ? plan.frame_color : Color{0.5, 0.5, 0.5}, false);
        strip.sensed = false;
        parts.push_back(strip.with(plan.frame == 1 ? plan.frame_surface : Surface{.texture = "brushed_metal", .size = 0.4, .gloss = 0.7, .metallic = 1.0}));
      }
    }
  }
  if (plan.style == Style::Sliding) {
    // 미닫이: 고정 판 (벽 가운데) · 위 레일 · 손잡이 (그리기만)
    const double h = door_height - kLift;
    parts.push_back(box(0, 0, width / 2.0 - 0.01, 0.018, kLift, h, plan.leaf_color).with(plan.leaf_surface));
    SolidPart rail = box(0, 0, width / 2.0 + 0.02, 0.012, door_height - 0.04, 0.03, {0.78, 0.8, 0.82}, false);
    rail.sensed = false;
    parts.push_back(rail.with({"brushed_metal", 0.4, 0.7}).metal());
  }
  return parts;
}

Door::Door(double width, double door_height, double wall_thickness, unsigned seed) : Door(width, door_height, wall_thickness, seed, plan_for(seed, width)) {}

Door::Door(double width, double door_height, double wall_thickness, unsigned seed, Style style, double open_angle)
    : Door(width, door_height, wall_thickness, seed, [&] {
        Plan plan = plan_for(seed, width);
        plan.style = style;
        plan.rest_angle = open_angle;
        return plan;
      }()) {}

Door::Door(double width, double door_height, double wall_thickness, unsigned seed, const Plan& plan)
    : Solid(worn(make_parts(width, door_height, wall_thickness, plan), seed, Wear::architecture()), 0.0),
      style_(plan.style),
      width_(width),
      height_(door_height),
      thickness_(wall_thickness) {
  rest_angle_ = plan.rest_angle;
  if (style_ == Style::Sliding) return;
  // 문짝 한 장 (경첩 축 = 원점, 문짝은 +x 로 뻗는다). 손잡이 · 패널 · 유리 · 발판판 은 면마다
  for (const auto& l : leaves_of(width, style_)) leaves_.push_back({l[0], l[1], l[2]});
  leaf_angles_.assign(leaves_.size(), rest_angle_);
  const double L = leaves_.front().length, h = door_height - kLift;
  const auto add = [&](std::shared_ptr<const srf_simulator::Mesh> mesh, double x, double y, double z, Color color, const Surface& s, double opacity = 1.0,
                       srf_engine::msgs::Quaternion q = kIdentity) {
    srf_simulator::RobotVisual vis;
    vis.type = srf_simulator::RobotVisualType::Mesh;
    vis.mesh = std::move(mesh);
    vis.transform = {{x, y, z}, q};
    vis.color = color;
    vis.texture = s.texture.empty() ? std::string() : texture_path(s.texture);
    vis.texture_size = s.size;
    vis.gloss = s.gloss;
    vis.roughness = s.roughness;
    vis.metallic = s.metallic;
    vis.opacity = opacity;
    leaf_visuals_.push_back(vis);
  };
  const Surface paint{"", 1.0, 0.0, 1.0, 1.0, roughness::kPaint}, glass{"", 1.0, 0.0, 1.0, 1.0, roughness::kGlass};
  const Surface& panel = plan.leaf_surface.metallic > 0.0 ? plan.leaf_surface : paint;  // 금속 문의 패널은 같은 철판을 누른 것
  const Color metal{0.8, 0.81, 0.83};
  const Surface metal_s{.texture = "brushed_metal", .size = 0.1, .gloss = 0.85, .metallic = 1.0};
  if (plan.glass == 2) {
    // 전면 유리: 얇은 유리 판 + 금속 테두리
    add(srf_simulator::rounded_box(L / 2.0, 0.006, h / 2.0, 0.002, 1), L / 2.0, 0, h / 2.0, {0.75, 0.87, 0.92}, glass, 0.3);
    add(srf_simulator::rounded_box(L / 2.0, kLeaf / 2.0, 0.03, 0.004, 1), L / 2.0, 0, 0.03, metal, metal_s);
    add(srf_simulator::rounded_box(L / 2.0, kLeaf / 2.0, 0.03, 0.004, 1), L / 2.0, 0, h - 0.03, metal, metal_s);
    add(srf_simulator::rounded_box(0.03, kLeaf / 2.0, h / 2.0, 0.004, 1), 0.03, 0, h / 2.0, metal, metal_s);
    add(srf_simulator::rounded_box(0.03, kLeaf / 2.0, h / 2.0, 0.004, 1), L - 0.03, 0, h / 2.0, metal, metal_s);
  } else {
    add(srf_simulator::rounded_box(L / 2.0, kLeaf / 2.0, h / 2.0, 0.006, 2), L / 2.0, 0, h / 2.0, plan.leaf_color, plan.leaf_surface);
    if (plan.panels) {  // 4 패널: 면마다 위 · 아래 두 줄 × 두 칸 (칠이 한 톤 어둡다)
      for (const double side : {-1.0, 1.0})
        for (const double x : {L * 0.3, L * 0.7})
          for (const double z : {h * 0.27, h * 0.73})
            add(srf_simulator::rounded_box(L * 0.18, 0.0015, h * 0.17, 0.003, 1), x, side * (kLeaf / 2.0 + 0.0015), z,
                {plan.leaf_color[0] * 0.9, plan.leaf_color[1] * 0.9, plan.leaf_color[2] * 0.9}, panel);
    }
    if (plan.glass == 1) {  // 시야창: 작은 유리 (양면)
      for (const double side : {-1.0, 1.0})
        add(srf_simulator::rounded_box(0.1, 0.0015, 0.26, 0.002, 1), L * 0.5, side * (kLeaf / 2.0 + 0.0025), h * 0.62, {0.75, 0.87, 0.92}, glass, 0.4);
    }
  }
  // 손잡이 (양면, 자유 끝 쪽 · 1 m 높이)
  const double xh = L - kHandleX, zh = 1.0;
  for (const double s : {-1.0, 1.0}) {
    const double face = s * (kLeaf / 2.0);
    switch (plan.handle) {
      case 0:  // 레버: 판 · 막대 (밖으로 꺾인다)
        add(srf_simulator::sweep({{xh, face, zh}, {xh, face + s * 0.045, zh}, {xh - 0.11, face + s * 0.045, zh}}, srf_simulator::circle_section(0.008, 10), {0, 0, 1}),
            0, 0, 0, metal, metal_s);
        add(srf_simulator::rounded_box(0.025, 0.005, 0.08, 0.004, 2), xh, face + s * 0.004, zh, metal, metal_s);
        break;
      case 1:  // 세로 바: 띄운 막대 두 개 (받침 · 바)
        add(srf_simulator::sweep({{xh, face, 0.92}, {xh, face + s * 0.04, 0.92}}, srf_simulator::circle_section(0.006, 8), {0, 0, 1}), 0, 0, 0, metal, metal_s);
        add(srf_simulator::sweep({{xh, face, 1.08}, {xh, face + s * 0.04, 1.08}}, srf_simulator::circle_section(0.006, 8), {0, 0, 1}), 0, 0, 0, metal, metal_s);
        add(srf_simulator::sweep({{xh, face + s * 0.04, 0.92}, {xh, face + s * 0.04, 1.08}}, srf_simulator::circle_section(0.011, 10), {0, 0, 1}), 0, 0, 0, metal,
            metal_s);
        break;
      case 2:  // 누름판 (금속 판, 밀면 열린다)
        add(srf_simulator::rounded_box(0.04, 0.002, 0.11, 0.003, 2), xh, face + s * 0.002, zh, metal, metal_s);
        break;
      default: {  // 노브: 둥근 손잡이 (축을 면에 수직으로)
        add(srf_simulator::lathe({{0.0, -0.006}, {0.03, -0.006}, {0.032, 0.0}, {0.03, 0.01}, {0.02, 0.02}, {0.0, 0.022}}, 24), xh, face + s * 0.02, zh, metal,
            metal_s, 1.0, about_x(-s * kPi / 2.0));
        break;
      }
    }
    if (plan.kick) add(srf_simulator::rounded_box(L / 2.0 - 0.03, 0.0012, 0.14, 0.002, 1), L / 2.0, s * (kLeaf / 2.0 + 0.0012), 0.16, metal, metal_s);
  }
  // 물리 몸 (문짝 상자 · 경첩 관절) 은 첫 tick 에 붙인다 (attach_leaves)
}

void Door::attach_leaves(srf_simulator::Physics& physics) {
  static std::atomic<int> counter{0};
  const int id = counter++;
  const double L = leaves_.front().length, h = height_ - kLift;
  for (std::size_t i = 0; i < leaves_.size(); ++i) {
    const Leaf& leaf_spec = leaves_[i];
    const std::string body = "door_leaf_" + std::to_string(id) + "_" + std::to_string(i);
    const std::string hinge = body + "_hinge";
    leaf_bodies_.push_back(body);
    hinges_.push_back(hinge);
    const double yaw = leaf_yaw(i);  // 몸은 쉬는 각만큼 열린 자세로 만든다 (관절 값 ref = rest_angle_ 이 이 자세다 — 닫힌 자세로 만들면 그림만 열리고 몸 · 광선은 닫힌 문이다)
    mjsBody* leaf = mjs_addBody(physics.world_body(), nullptr);
    mjs_setString(leaf->name, body.c_str());
    leaf_holders_.push_back(leaf);
    leaf->pos[0] = pose.x + std::cos(pose.theta) * leaf_spec.hinge_x, leaf->pos[1] = pose.y + std::sin(pose.theta) * leaf_spec.hinge_x, leaf->pos[2] = base_z() + kLift;
    leaf->quat[0] = std::cos(yaw / 2.0), leaf->quat[3] = std::sin(yaw / 2.0);
    mjsJoint* joint = mjs_addJoint(leaf, nullptr);
    mjs_setString(joint->name, hinge.c_str());
    joint->type = mjJNT_HINGE;
    joint->axis[0] = 0, joint->axis[1] = 0, joint->axis[2] = leaf_spec.side;  // +면 문이 +y 쪽으로 열린다
    joint->limited = mjLIMITED_TRUE;
    joint->range[0] = 0.0, joint->range[1] = kOpenLimit;
    joint->ref = rest_angle_;        // 처음부터 쉬는 자리에 (열린 채로 놓인 문)
    joint->damping = 6.0;            // 도어클로저: 천천히
    joint->stiffness = 4.0;          // 쉬는 자리로 당기는 스프링 (닫힌 문은 닫히는 쪽으로)
    joint->springref = rest_angle_;
    mjsGeom* panel = mjs_addGeom(leaf, nullptr);
    panel->type = mjGEOM_BOX;
    panel->size[0] = L / 2.0, panel->size[1] = kLeaf / 2.0, panel->size[2] = h / 2.0;
    panel->pos[0] = L / 2.0, panel->pos[2] = h / 2.0;
    panel->mass = 22.0;
    panel->contype = srf_simulator::kEnvironmentContype;
    panel->conaffinity = srf_simulator::kEnvironmentConaffinity;
    panel->group = srf_simulator::kEnvironmentGroup;
  }
  physics.changed();
}

double Door::leaf_yaw(std::size_t i) const {
  const double psi = leaves_[i].side > 0 ? 0.0 : kPi;  // 오른쪽 경첩 문짝은 몸을 반 바퀴 돌려 둔다 (+x 로 뻗게)
  return pose.theta + psi + leaves_[i].side * rest_angle_;
}

void Door::moved() {
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  for (std::size_t i = 0; physics != nullptr && i < leaf_holders_.size(); ++i) {
    const double yaw = leaf_yaw(i);
    const double pos[3] = {pose.x + std::cos(pose.theta) * leaves_[i].hinge_x, pose.y + std::sin(pose.theta) * leaves_[i].hinge_x, base_z() + kLift};
    const double quat[4] = {std::cos(yaw / 2.0), 0.0, 0.0, std::sin(yaw / 2.0)};
    std::copy_n(pos, 3, leaf_holders_[i]->pos), std::copy_n(quat, 4, leaf_holders_[i]->quat);
    const int id = physics->body(leaf_bodies_[i]);
    if (id < 0) continue;
    auto* model = const_cast<mjModel*>(physics->model());  // 도는 모델의 자리도 (다시 만들지 않는다)
    std::copy_n(pos, 3, model->body_pos + 3 * id), std::copy_n(quat, 4, model->body_quat + 4 * id);
  }
}

void Door::detach(srf_simulator::Physics& physics) {
  for (auto* leaf : leaf_holders_) mjs_detachBody(physics.spec(), leaf);
  if (!leaf_holders_.empty()) physics.changed();
  leaf_holders_.clear(), leaf_bodies_.clear(), hinges_.clear();
  Solid::detach(physics);
}

void Door::tick(double time, double dt) {
  Solid::tick(time, dt);
  srf_simulator::Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (physics == nullptr || leaves_.empty()) return;
  if (leaf_bodies_.empty()) attach_leaves(*physics);
  const mjModel* model = physics->model();
  const mjData* data = physics->data();
  if (model == nullptr || data == nullptr) return;
  for (std::size_t i = 0; i < hinges_.size(); ++i) {
    if (const int j = physics->joint(hinges_[i]); j >= 0) leaf_angles_[i] = data->qpos[model->jnt_qposadr[j]];
  }
}

void Door::visuals(std::vector<srf_simulator::RobotVisual>& out) const {
  Solid::visuals(out);
  // 문짝: 오브젝트 자리 · 경첩 자리 · 관절 각 (물리가 없으면 쉬는 자리 각) 으로 놓는다
  srf_engine::msgs::Transform object{{pose.x, pose.y, base_z()}, srf_engine::math::from_yaw(pose.theta)};
  for (std::size_t i = 0; i < leaves_.size(); ++i) {
    const Leaf& leaf = leaves_[i];
    const double theta = leaf_angles_[i];
    const double psi = leaf.side > 0 ? 0.0 : kPi;
    const srf_engine::msgs::Transform hinge{{leaf.hinge_x, 0.0, kLift}, srf_engine::math::from_yaw(psi + leaf.side * theta)};
    const srf_engine::msgs::Transform at = srf_engine::math::compose(object, hinge);
    for (auto visual : leaf_visuals_) {
      visual.transform = srf_engine::math::compose(at, visual.transform);
      out.push_back(visual);
    }
  }
}

}  // namespace srf_simulator
