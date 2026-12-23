#include "srf_simulator/objects/solid/solid.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>

#include "srf_engine/math.hpp"
#include "srf_simulator/physics.hpp"

namespace srf_simulator {


namespace {
constexpr double kPi = 3.14159265358979323846;

double volume(const SolidPart& p) {
  const double ball = 4.0 / 3.0 * kPi * p.a * p.a * p.a;
  switch (p.shape) {
    case SolidShape::Box: return 8.0 * p.a * p.b * (p.height / 2.0);
    case SolidShape::Cylinder: return kPi * p.a * p.a * p.height;
    case SolidShape::Sphere: return ball;
    case SolidShape::Capsule: return kPi * p.a * p.a * std::max(0.0, p.height - 2.0 * p.a) + ball;
    case SolidShape::Mesh: return 0.0;
  }
  return 0.0;
}

// 부품 방향: 오브젝트 기준 yaw 다음 pitch (w, x, y, z)
std::array<double, 4> part_quat(double yaw, double pitch) {
  const double cy = std::cos(yaw / 2.0), sy = std::sin(yaw / 2.0), cp = std::cos(pitch / 2.0), sp = std::sin(pitch / 2.0);
  return {cy * cp, -sy * sp, cy * sp, sy * cp};  // q_yaw(z) * q_pitch(y)
}
}  // namespace

Solid::Solid(std::vector<SolidPart> parts, double solid_mass) : parts_(std::move(parts)) {
  mass = solid_mass;
  is_static = solid_mass <= 0.0;
  sides = 0;  // 화면은 visuals() 로 그린다 (원기둥 · 다각기둥 경로를 쓰지 않는다)
  for (const auto& part : parts_) height = std::max(height, part.z0 + part.height);
  if (!parts_.empty()) color = parts_.front().color;
}

Solid::Solid(SolidShape shape, double a, double b, double solid_height, double solid_mass, std::array<double, 3> solid_color)
    : Solid({SolidPart{shape, 0.0, 0.0, a, b, 0.0, solid_height, 0.0, solid_color, true, false}}, solid_mass) {}

// 고정 물체 부품의 월드 자리 · 방향 (지금 pose 기준)
std::pair<std::array<double, 3>, std::array<double, 4>> Solid::static_pose(const SolidPart& part) const {
  const double wx = pose.x + std::cos(pose.theta) * part.x - std::sin(pose.theta) * part.y;
  const double wy = pose.y + std::sin(pose.theta) * part.x + std::cos(pose.theta) * part.y;
  return {{wx, wy, part.z0 + part.height / 2.0}, part_quat(pose.theta + part.yaw, part.pitch)};
}

void Solid::move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) {
  pose = new_pose;
  z = is_static ? 0.0 : std::max(0.0, new_z);
  velocity = {0.0, 0.0};
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (!attached_ || physics == nullptr) return;
  if (!is_static) {
    const int id = physics->body(body);
    const Pose3D before = physics->body_pose(id);
    Pose3D placed;
    placed.x = pose.x, placed.y = pose.y, placed.z = z + 0.002;
    placed.q = {std::cos(pose.theta / 2.0), 0.0, 0.0, std::sin(pose.theta / 2.0)};
    physics->place(body, placed);
    // 새 자리가 다른 물체와 5 mm 넘게 겹치면 가지 않는다 (직전 자리에 남는다): 겹친 채 놓으면 물리가 한 번에 밀어내 물체가 튀어 오른다.
    //   사람이 끌다가 다른 물건에 막히는 것과 같다
    const mjModel* m = physics->model();
    const mjData* d = physics->data();
    for (int i = 0; i < d->ncon; ++i) {
      const auto& c = d->contact[i];
      const bool mine = m->geom_bodyid[c.geom[0]] == id || m->geom_bodyid[c.geom[1]] == id;
      if (mine && c.dist < -0.005) {
        physics->place(body, before);
        pose = {before.x, before.y, before.yaw()};
        z = before.z;
        orientation = before.q;
        return;
      }
    }
    orientation = placed.q;
    return;
  }
  for (const auto& [name, index] : static_geoms_) {
    const auto [pos, quat] = static_pose(parts_[index]);
    physics->set_geom_pose(name, pos, quat);
  }
}

void Solid::attach(Physics& physics) {
  attached_ = true;
  static std::atomic<int> counter{0};
  mjsBody* holder = physics.world_body();
  const double c = std::cos(pose.theta / 2.0), s = std::sin(pose.theta / 2.0);
  double total_volume = 0.0;
  for (const auto& part : parts_) {
    if (part.collides) total_volume += volume(part);
  }
  if (!is_static) {
    body = "solid_" + std::to_string(counter++);
    holder = mjs_addBody(physics.world_body(), nullptr);
    mjs_setString(holder->name, body.c_str());
    holder->pos[0] = pose.x, holder->pos[1] = pose.y, holder->pos[2] = 0.002;  // 몸 원점은 바닥 위 발자국 가운데
    holder->quat[0] = c, holder->quat[3] = s;
    mjs_setString(mjs_addFreeJoint(holder)->name, (body + "_free").c_str());
  }
  const bool scanned = std::any_of(parts_.begin(), parts_.end(), [](const SolidPart& part) { return part.scan_mesh; });
  for (const auto& part : parts_) {
    if (part.shape == SolidShape::Mesh ? !part.scan_mesh : !part.sensed) continue;  // 메시 · 겉모양 조각은 화면에만 (MuJoCo 형상이 늘면 물리 · 광선이 느려진다)
    mjsGeom* g = part.scan_mesh ? physics.add_mesh_geom(holder, *part.mesh) : mjs_addGeom(holder, nullptr);
    g->size[0] = part.a;
    switch (part.shape) {
      case SolidShape::Box: g->type = mjGEOM_BOX, g->size[1] = part.b, g->size[2] = part.height / 2.0; break;
      case SolidShape::Cylinder: g->type = mjGEOM_CYLINDER, g->size[1] = part.height / 2.0; break;
      case SolidShape::Sphere: g->type = mjGEOM_SPHERE; break;
      case SolidShape::Capsule: g->type = mjGEOM_CAPSULE, g->size[1] = std::max(1e-4, part.height / 2.0 - part.a); break;
      case SolidShape::Mesh: break;
    }
    if (is_static) {  // 고정: 월드 몸에 직접 (자리와 방향을 geom 이 가진다). 이름을 붙여 두고 옮길 때 찾는다
      static std::atomic<int> geom_counter{0};
      const std::string name = "static_geom_" + std::to_string(geom_counter++);
      mjs_setString(g->name, name.c_str());
      const auto [pos, quat] = static_pose(part);
      for (int i = 0; i < 3; ++i) g->pos[i] = pos[static_cast<std::size_t>(i)];
      for (int i = 0; i < 4; ++i) g->quat[i] = quat[static_cast<std::size_t>(i)];
      static_geoms_.emplace_back(name, static_cast<std::size_t>(&part - parts_.data()));
    } else {
      g->pos[0] = part.x, g->pos[1] = part.y, g->pos[2] = part.z0 + part.height / 2.0;
      const auto q = part_quat(part.yaw, part.pitch);
      for (int i = 0; i < 4; ++i) g->quat[i] = q[static_cast<std::size_t>(i)];
      g->mass = part.collides ? mass * volume(part) / std::max(total_volume, 1e-9) : 1e-3;
      g->friction[0] = 0.6;
    }
    // collides = false: 부딪히지는 않지만 (contype 0) 같은 group 에 둬서 라이다 · 깊이 카메라 광선은 맞는다 (천장 · 조명 · 모니터도 센서에는 보여야 한다)
    g->contype = part.collides ? kEnvironmentContype : 0;
    g->conaffinity = part.collides ? kEnvironmentConaffinity : 0;
    g->group = scanned && !part.visible ? kCollisionGroup : kEnvironmentGroup;
  }
  physics.changed();
}

namespace {
// 바닥에 눕힌 곱하기 판 (접촉 그림자)
srf_simulator::RobotVisual contact_decal(const srf_engine::msgs::Transform& at, double size_x, double size_y, const char* texture, double darkness) {
  srf_simulator::RobotVisual v;
  v.type = RobotVisualType::Box;
  v.decal = true;
  v.size = {size_x, size_y, 0.0};
  v.transform = at;
  v.texture = texture_path(texture);
  const double k = 1.0 - darkness;  // 흰색 쪽으로 밀어 옅게
  v.color = {1.0, 1.0, 1.0};
  (void)k;
  return v;
}
}  // namespace

std::shared_ptr<const srf_simulator::Mesh> image_quad(double w, double h) {
  auto mesh = std::make_shared<srf_simulator::Mesh>();
  const float hw = static_cast<float>(w / 2.0), hh = static_cast<float>(h / 2.0);
  mesh->positions = {{0.0F, -hw, -hh}, {0.0F, hw, -hh}, {0.0F, hw, hh}, {0.0F, -hw, hh}};
  mesh->normals.assign(4, {1.0F, 0.0F, 0.0F});
  mesh->uvs = {{0.0F, 1.0F}, {1.0F, 1.0F}, {1.0F, 0.0F}, {0.0F, 0.0F}};
  mesh->indices = {0, 1, 2, 0, 2, 3};
  return mesh;
}

std::shared_ptr<const srf_simulator::Mesh> image_grid(double w, double h, int nx, int ny) {
  auto mesh = std::make_shared<srf_simulator::Mesh>();
  nx = std::max(1, nx), ny = std::max(1, ny);
  for (int j = 0; j <= ny; ++j)
    for (int i = 0; i <= nx; ++i) {
      const float u = static_cast<float>(i) / static_cast<float>(nx), t = static_cast<float>(j) / static_cast<float>(ny);
      mesh->positions.push_back({0.0F, static_cast<float>((u - 0.5) * w), static_cast<float>((t - 0.5) * h)});
      mesh->normals.push_back({1.0F, 0.0F, 0.0F});
      mesh->uvs.push_back({u, 1.0F - t});
    }
  const auto at = [nx](int i, int j) { return static_cast<std::uint32_t>(j * (nx + 1) + i); };
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i) mesh->indices.insert(mesh->indices.end(), {at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j), at(i + 1, j + 1), at(i, j + 1)});
  return mesh;
}

std::shared_ptr<const srf_simulator::Mesh> image_disc(double radius, double image_radius, int segments) {
  auto mesh = std::make_shared<srf_simulator::Mesh>();
  mesh->positions.push_back({0.0F, 0.0F, 0.0F});
  mesh->normals.push_back({0.0F, 0.0F, 1.0F});
  mesh->uvs.push_back({0.5F, 0.5F});
  for (int i = 0; i <= segments; ++i) {
    const double a = 2.0 * 3.14159265358979323846 * i / segments, c = std::cos(a), s = std::sin(a);
    mesh->positions.push_back({static_cast<float>(radius * c), static_cast<float>(radius * s), 0.0F});
    mesh->normals.push_back({0.0F, 0.0F, 1.0F});
    mesh->uvs.push_back({static_cast<float>(0.5 + image_radius * c), static_cast<float>(0.5 - image_radius * s)});
  }
  for (int i = 1; i <= segments; ++i) mesh->indices.insert(mesh->indices.end(), {0U, static_cast<std::uint32_t>(i), static_cast<std::uint32_t>(i + 1)});
  return mesh;
}

std::shared_ptr<const srf_simulator::Mesh> planar_uv(const srf_simulator::Mesh& source, double radius) {
  auto mesh = std::make_shared<srf_simulator::Mesh>(source);
  mesh->uvs.resize(mesh->positions.size());
  for (std::size_t i = 0; i < mesh->positions.size(); ++i)
    mesh->uvs[i] = {static_cast<float>(0.5 + mesh->positions[i][0] / (2.0 * radius)), static_cast<float>(0.5 - mesh->positions[i][1] / (2.0 * radius))};
  return mesh;
}

std::shared_ptr<const srf_simulator::Mesh> image_flat(double along_x, double along_y, bool up) {
  auto mesh = std::make_shared<srf_simulator::Mesh>();
  const float hx = static_cast<float>(along_x / 2.0), hy = static_cast<float>(along_y / 2.0), n = up ? 1.0F : -1.0F;
  // 그림 (v 세로 = 위가 +x). 위에서 내려다보면 화면 오른쪽이 −y, 아래에서 올려다보면 +y — 어느 쪽에서 보아도 그림이 뒤집히지 않게 y 를 고른다
  const float s = up ? -1.0F : 1.0F;
  mesh->positions = {{hx, -s * hy, 0.0F}, {hx, s * hy, 0.0F}, {-hx, s * hy, 0.0F}, {-hx, -s * hy, 0.0F}};
  mesh->normals.assign(4, {0.0F, 0.0F, n});
  mesh->uvs = {{0.0F, 0.0F}, {1.0F, 0.0F}, {1.0F, 1.0F}, {0.0F, 1.0F}};
  mesh->indices = {0, 2, 1, 0, 3, 2};  // 보는 쪽에서 반시계
  return mesh;
}

void Solid::emit_light(double x, double y, double z, Color color, double intensity, double range) {
  srf_simulator::Light light;
  light.position = {x, y, z};
  light.color = color;
  light.intensity = intensity;
  light.range = range;
  lights_.push_back(light);
}

void Solid::lights(std::vector<srf_simulator::Light>& out) const {
  if (lights_.empty()) return;
  srf_engine::msgs::Transform object;
  object.translation = {pose.x, pose.y, is_static ? 0.0 : z};
  object.rotation = srf_engine::math::from_yaw(pose.theta);
  for (auto light : lights_) {
    light.position = srf_engine::math::apply(object, light.position);
    out.push_back(light);
  }
}

void Solid::tick(double, double) {
  if (attached_ || world == nullptr || world->physics() == nullptr) return;
  attach(*world->physics());
}

void Solid::visuals(std::vector<RobotVisual>& out) const {
  srf_engine::msgs::Transform object;
  object.translation = {pose.x, pose.y, is_static ? 0.0 : z};
  object.rotation = is_static ? srf_engine::math::from_yaw(pose.theta)
                              : srf_engine::msgs::Quaternion{orientation[1], orientation[2], orientation[3], orientation[0]};
  // 접촉 그림자: 바닥 (마루 윗면 3 mm) 바로 위에 눕힌 판
  if (contact_shadow_ != ContactShadow::None && (is_static || z < 0.05)) {
    double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
    for (const auto& part : parts_) {
      if (part.shape == SolidShape::Mesh || part.z0 > 0.03 || (!part.collides && part.visible)) continue;  // 바닥에 닿는 충돌 부품만
      const double r = part.shape == SolidShape::Box ? std::hypot(part.a, part.b) : part.a;
      const double ax = part.shape == SolidShape::Box ? std::fabs(std::cos(part.yaw)) * part.a + std::fabs(std::sin(part.yaw)) * part.b : r;
      const double ay = part.shape == SolidShape::Box ? std::fabs(std::sin(part.yaw)) * part.a + std::fabs(std::cos(part.yaw)) * part.b : r;
      x0 = std::min(x0, part.x - ax), x1 = std::max(x1, part.x + ax), y0 = std::min(y0, part.y - ay), y1 = std::max(y1, part.y + ay);
    }
    if (x1 > x0) {
      srf_engine::msgs::Transform flat;
      flat.translation = {pose.x, pose.y, 0.007};  // 마루 윗면 (3 mm) 보다 4 mm 위 — 깊이 정밀도로 마루에 가려지지 않게
      flat.rotation = srf_engine::math::from_yaw(pose.theta);
      if (contact_shadow_ == ContactShadow::Edge) {  // 벽: 양쪽 면 아래 띠
        for (const double side : {y0, y1}) {
          srf_engine::msgs::Transform local{{(x0 + x1) / 2.0, side, 0.0}, {0, 0, 0, 1}};
          out.push_back(contact_decal(srf_engine::math::compose(flat, local), x1 - x0, 0.5, "contact_edge.png", 0.6));
        }
      } else {
        const double grow = 0.12 + 0.15 * std::max(0.0, height - 0.5) / 2.0;  // 키 큰 것은 그림자가 조금 더 번진다
        srf_engine::msgs::Transform local{{(x0 + x1) / 2.0, (y0 + y1) / 2.0, 0.0}, {0, 0, 0, 1}};
        out.push_back(contact_decal(srf_engine::math::compose(flat, local), x1 - x0 + 2.0 * grow, y1 - y0 + 2.0 * grow, "contact_shadow.png", 0.6));
      }
    }
  }
  for (const auto& part : parts_) {
    if (!part.visible) continue;
    RobotVisual v;
    switch (part.shape) {
      case SolidShape::Box: v.type = RobotVisualType::Box; break;
      case SolidShape::Cylinder: v.type = RobotVisualType::Cylinder; break;
      case SolidShape::Sphere: v.type = RobotVisualType::Sphere; break;
      case SolidShape::Capsule: v.type = RobotVisualType::Capsule; break;
      case SolidShape::Mesh: v.type = RobotVisualType::Mesh, v.mesh = part.mesh; break;
    }
    v.color = part.color;
    v.overhead = part.overhead;
    // 실제 물건은 모두 질감이 있다: 그림을 안 정한 부품은 밝고 무늬 없는 플라스틱 질감 (미세 굴곡 · 거칠기) 에 색을 곱한다
    v.texture = texture_path(part.surface.texture.empty() ? std::string("plastic_1") : part.surface.texture);
    v.texture_size = part.surface.texture.empty() ? 0.3 : part.surface.size;
    v.gloss = part.surface.gloss;
    v.opacity = part.surface.opacity;
    v.contrast = part.surface.contrast;
    v.roughness = part.surface.roughness;
    v.metallic = part.surface.metallic;
    v.emission = part.emission;
    if (part.shape == SolidShape::Box) v.size = {2 * part.a, 2 * part.b, part.height};
    else v.radius = part.a, v.length = part.height;  // 구는 radius 만 쓴다
    srf_engine::msgs::Transform local;
    local.translation = {part.x, part.y, part.shape == SolidShape::Mesh ? part.z0 : part.z0 + part.height / 2.0};
    const auto q = part_quat(part.yaw, part.pitch);
    local.rotation = {q[1], q[2], q[3], q[0]};
    v.transform = srf_engine::math::compose(object, local);
    out.push_back(v);
  }
}

}  // namespace srf_simulator
