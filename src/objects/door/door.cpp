#include "srf_simulator/objects/door/door.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <atomic>
#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_engine/math.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/objects/solid/texture_path.hpp"

namespace srf_simulator {

namespace {
constexpr double kLeaf = 0.04;  // 문짝 두께
}  // namespace

Door::Door(double width, double door_height, double wall_thickness, unsigned seed)
    : Solid(worn(make_parts(width, door_height, wall_thickness, seed), seed, Wear::architecture()), 0.0), width_(width), height_(door_height), thickness_(wall_thickness), seed_(seed) {
  Variation v(seed);
  const std::string wood = texture_path(v.material("wood", {1, 2, 3, 4}));
  // 문짝 모양 (경첩 축 = 원점, 문짝은 +x 로 뻗는다): 판 · 손잡이 (양쪽) · 아래 긁힘
  const auto visual = [&](std::shared_ptr<const srf_simulator::Mesh> mesh, double x, double y, double z, Color color, const std::string& texture, double size, double gloss) {
    srf_simulator::RobotVisual vis;
    vis.type = srf_simulator::RobotVisualType::Mesh;
    vis.mesh = std::move(mesh);
    vis.transform = {{x, y, z}, {0, 0, 0, 1}};
    vis.color = color;
    vis.texture = texture;
    vis.texture_size = size;
    vis.gloss = gloss;
    leaf_visuals_.push_back(vis);
  };
  const double w = width - 0.02, h = door_height - 0.01;
  visual(srf_simulator::rounded_box(w / 2.0, kLeaf / 2.0, h / 2.0, 0.006, 2), w / 2.0 + 0.005, 0, h / 2.0, v.shade({0.95, 0.9, 0.85}, 0.05), wood, 0.8, 0.35);
  const std::string metal = texture_path(v.material("metal", {3, 4}));
  for (const double side : {-1.0, 1.0}) {
    visual(srf_simulator::sweep({{w - 0.07, side * (kLeaf / 2.0), 1.0}, {w - 0.07, side * (kLeaf / 2.0 + 0.05), 1.0}, {w - 0.19, side * (kLeaf / 2.0 + 0.05), 1.0}},
                                srf_simulator::circle_section(0.009, 12), {0, 0, 1}),
           0, 0, 0, {0.8, 0.81, 0.83}, metal, 0.1, 0.85);
    visual(srf_simulator::rounded_box(0.025, 0.005, 0.08, 0.004, 2), w - 0.07, side * (kLeaf / 2.0 + 0.004), 1.0, {0.8, 0.81, 0.83}, metal, 0.1, 0.85);
  }
  if (v.chance(0.6)) visual(srf_simulator::rounded_box(v.uniform(0.15, 0.35), kLeaf / 2.0 + 0.0008, 0.06, 0.001, 1), w / 2.0, 0, 0.12, {0.55, 0.5, 0.45}, "", 1.0, 0.1);
}

std::vector<SolidPart> Door::make_parts(double width, double door_height, double wall_thickness, unsigned seed) {
  Variation v(seed);
  const Color frame = v.shade({0.92, 0.92, 0.9}, 0.03);
  const Surface paint{"plastic_1", 0.4, 0.4};
  // 문틀: 양옆 기둥 · 위 인방 (벽 두께만큼, 문틀 테두리가 벽보다 조금 나온다)
  return {box(-width / 2.0 - 0.03, 0, 0.03, wall_thickness / 2.0 + 0.01, 0.0, door_height + 0.05, frame).with(paint),
          box(width / 2.0 + 0.03, 0, 0.03, wall_thickness / 2.0 + 0.01, 0.0, door_height + 0.05, frame).with(paint),
          box(0, 0, width / 2.0 + 0.06, wall_thickness / 2.0 + 0.01, door_height, 0.05, frame).with(paint)};
}

void Door::attach_leaf(srf_simulator::Physics& physics) {
  static std::atomic<int> counter{0};
  const int id = counter++;
  leaf_body_ = "door_leaf_" + std::to_string(id);
  hinge_ = leaf_body_ + "_hinge";
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  const double hx = pose.x + c * (-width_ / 2.0) - s * (-thickness_ / 2.0 + kLeaf / 2.0);  // 경첩: 개구부 −x 끝, 벽 바깥쪽 면에 붙게
  const double hy = pose.y + s * (-width_ / 2.0) + c * (-thickness_ / 2.0 + kLeaf / 2.0);
  mjsBody* leaf = mjs_addBody(physics.world_body(), nullptr);
  mjs_setString(leaf->name, leaf_body_.c_str());
  leaf->pos[0] = hx, leaf->pos[1] = hy, leaf->pos[2] = 0.005;
  leaf->quat[0] = std::cos(pose.theta / 2.0), leaf->quat[3] = std::sin(pose.theta / 2.0);
  mjsJoint* hinge = mjs_addJoint(leaf, nullptr);
  mjs_setString(hinge->name, hinge_.c_str());
  hinge->type = mjJNT_HINGE;
  hinge->axis[0] = 0, hinge->axis[1] = 0, hinge->axis[2] = 1;
  hinge->limited = mjLIMITED_TRUE;
  hinge->range[0] = 0.0, hinge->range[1] = 1.7;  // +y 쪽으로만 열린다 (문틀에 막혀 반대로는 안 간다)
  hinge->damping = 6.0;                         // 도어클로저: 천천히
  hinge->stiffness = 4.0;                       // 닫히는 쪽으로 당기는 스프링
  hinge->springref = 0.0;
  mjsGeom* panel = mjs_addGeom(leaf, nullptr);
  panel->type = mjGEOM_BOX;
  const double w = width_ - 0.02, h = height_ - 0.01;
  panel->size[0] = w / 2.0, panel->size[1] = kLeaf / 2.0, panel->size[2] = h / 2.0;
  panel->pos[0] = w / 2.0 + 0.005, panel->pos[2] = h / 2.0;
  panel->mass = 22.0;
  panel->contype = srf_simulator::kEnvironmentContype;
  panel->conaffinity = srf_simulator::kEnvironmentConaffinity;
  panel->group = srf_simulator::kEnvironmentGroup;
  physics.changed();
}

void Door::tick(double time, double dt) {
  Solid::tick(time, dt);
  srf_simulator::Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (physics == nullptr) return;
  if (leaf_body_.empty()) attach_leaf(*physics);
  const mjModel* model = physics->model();
  const mjData* data = physics->data();
  const int body_id = physics->body(leaf_body_);
  if (model == nullptr || data == nullptr || body_id < 0) return;
  const mjtNum* p = data->xpos + 3 * body_id;
  const mjtNum* q = data->xquat + 4 * body_id;
  leaf_pose_ = {{p[0], p[1], p[2]}, {q[1], q[2], q[3], q[0]}};
  if (const int j = physics->joint(hinge_); j >= 0) opening_ = data->qpos[model->jnt_qposadr[j]];
}

void Door::visuals(std::vector<srf_simulator::RobotVisual>& out) const {
  Solid::visuals(out);
  for (auto visual : leaf_visuals_) {
    visual.transform = srf_engine::math::compose(leaf_pose_, visual.transform);
    out.push_back(visual);
  }
}

}  // namespace srf_simulator
