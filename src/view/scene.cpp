#include "srf_simulator/view/scene.hpp"

#include <algorithm>
#include <cmath>

#include "srf_engine/math.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;

QColor to_color(const std::array<double, 3>& rgb, int alpha) {
  const auto channel = [](double v) { return static_cast<int>(std::clamp(v, 0.0, 1.0) * 255.0); };
  return QColor(channel(rgb[0]), channel(rgb[1]), channel(rgb[2]), alpha);
}

QVector3D to_q(const srf_engine::msgs::Vector3& v) { return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)}; }

// 지역 점 · 방향을 월드로
QVector3D point(const srf_engine::msgs::Transform& t, double x, double y, double z) { return to_q(srf_engine::math::apply(t, srf_engine::msgs::Vector3{x, y, z})); }
QVector3D direction(const srf_engine::msgs::Transform& t, double x, double y, double z) {
  return to_q(srf_engine::math::rotate(t.rotation, srf_engine::msgs::Vector3{x, y, z}));
}

// 곡면을 몇 조각으로: 최소 32 (윤곽 없이 부드럽게 보일 만큼)
int smooth(int segments) { return std::max(32, segments); }
}  // namespace

void Scene::assemble(const SimulatorSnapshot* snapshot, const QVector3D& eye, CeilingMode ceiling) {
  eye_ = eye;
  faces_.clear();
  meshes_.clear();
  for (const auto& wall : walls_) {
    const srf_engine::msgs::Transform transform{{wall.center_x, wall.center_y, wall.height / 2.0}, srf_engine::math::from_yaw(wall.yaw)};
    add_box(transform, {wall.half_x * 2.0, wall.half_y * 2.0, wall.height}, Look{QColor(215, 220, 232, 235), QColor(250, 252, 255, 255)});
  }
  if (snapshot == nullptr) return;
  for (const auto& object : snapshot->objects) {
    if (object.sides <= 0 || object.radius <= 0.0) continue;  // 스스로 visuals() 로 그리는 물체 (집기용으로만 실려 온다)
    const srf_engine::msgs::Transform transform{{object.pose.x, object.pose.y, object.z + object.height / 2.0},
                                                srf_engine::math::from_yaw(object.pose.theta)};
    const QColor color = to_color(object.color, 230);
    add_cylinder(transform, object.radius, object.height, object.sides, Look{color, color.lighter(130)});
  }
  for (const auto& visual : snapshot->visuals) {
    if (visual.overhead && ceiling != CeilingMode::Show) {  // 천장: Auto 는 카메라가 그 아랫면보다 높이 있으면 (위에서 내려다보면) 안을 보이게 숨긴다
      const double half = visual.type == RobotVisualType::Box      ? visual.size[2] / 2.0
                          : visual.type == RobotVisualType::Sphere ? visual.radius
                          : visual.type == RobotVisualType::Mesh   ? 0.0
                                                                   : visual.length / 2.0;
      if (ceiling == CeilingMode::Hide || static_cast<double>(eye.z()) > visual.transform.translation.z - half) continue;
    }
    // 실제 물체는 윤곽선이 없다: 면의 밝기 차이 (조명) 로 모서리가 보인다
    const Look look{to_color(visual.color, 255), QColor(0, 0, 0, 0), visual.texture, static_cast<float>(visual.texture_size), static_cast<float>(visual.gloss * (1.5 - visual.roughness.value_or(0.5))),  // 거칠기: GPU 셰이더의 맵과 같은 식 (맵 없음 = 0.5)
                    static_cast<float>(visual.emission), static_cast<float>(visual.metallic.value_or(-1.0)), visual.decal};
    if (visual.decal) {
      add_decal(visual.transform, visual.size[0], visual.size[1], look);
      continue;
    }
    switch (visual.type) {
      case RobotVisualType::Box: add_box(visual.transform, visual.size, look); break;
      case RobotVisualType::Cylinder: add_cylinder(visual.transform, visual.radius, visual.length, visual.sides, look); break;
      case RobotVisualType::Sphere: add_sphere(visual.transform, visual.radius, visual.sides, look); break;
      case RobotVisualType::Capsule: add_capsule(visual.transform, visual.radius, visual.length, visual.sides, look); break;
      case RobotVisualType::Mesh:
        if (visual.mesh) meshes_.push_back(MeshDraw{visual.mesh, visual.transform, look.fill, look.texture, look.texture_size, look.gloss, look.emission, look.metallic});
        break;
    }
  }
}

Face& Scene::add_face(const std::vector<QVector3D>& points, const Look& look) {
  QVector3D center;
  for (const auto& p : points) center += p;
  if (!points.empty()) center /= static_cast<float>(points.size());
  Face face{points, look.fill, look.outline, (eye_ - center).lengthSquared()};
  face.texture = look.texture;
  face.gloss = look.gloss;
  face.emission = look.emission;
  face.metallic = look.metallic;
  face.decal = look.decal;
  faces_.push_back(std::move(face));
  return faces_.back();
}

void Scene::add_box(const srf_engine::msgs::Transform& transform, const std::array<double, 3>& size, const Look& look) {
  const double hx = size[0] / 2.0, hy = size[1] / 2.0, hz = size[2] / 2.0;
  std::array<QVector3D, 8> corners;
  int index = 0;
  for (int sx : {-1, 1}) {
    for (int sy : {-1, 1}) {
      for (int sz : {-1, 1}) corners[static_cast<std::size_t>(index++)] = point(transform, sx * hx, sy * hy, sz * hz);
    }
  }
  const float tile = std::max(1e-3F, look.texture_size);
  const auto face = [&](int a, int b, int c, int d) {
    Face& f = add_face({corners[static_cast<std::size_t>(a)], corners[static_cast<std::size_t>(b)], corners[static_cast<std::size_t>(c)],
                        corners[static_cast<std::size_t>(d)]},
                       look);
    if (look.texture.empty()) return;
    // 평면 그림 좌표: 첫 모서리 방향이 u, 다음 모서리 방향이 v (m 단위 / 타일)
    const QVector3D e1 = (f.points[1] - f.points[0]).normalized(), e2 = (f.points[3] - f.points[0]).normalized();
    for (const auto& p : f.points) f.uvs.emplace_back(QVector3D::dotProduct(p - f.points[0], e1) / tile, QVector3D::dotProduct(p - f.points[0], e2) / tile);
  };
  face(0, 2, 3, 1);
  face(4, 5, 7, 6);
  face(0, 1, 5, 4);
  face(2, 6, 7, 3);
  face(0, 4, 6, 2);
  face(1, 3, 7, 5);
}

void Scene::add_cylinder(const srf_engine::msgs::Transform& transform, double radius, double length, int segments, const Look& look) {
  const int count = look.outline.alpha() == 0 ? smooth(segments) : std::max(3, segments);
  const double half = length / 2.0;
  const float tile = std::max(1e-3F, look.texture_size);
  const bool textured = !look.texture.empty();
  std::vector<QVector3D> bottom, top, normal;
  std::vector<double> u;
  for (int i = 0; i <= count; ++i) {  // 처음 점을 끝에 한 번 더 (그림 좌표 u 가 이어지게)
    const double angle = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(count);
    const double c = std::cos(angle), s = std::sin(angle);
    bottom.push_back(point(transform, radius * c, radius * s, -half));
    top.push_back(point(transform, radius * c, radius * s, half));
    normal.push_back(direction(transform, c, s, 0.0));
    u.push_back(angle * radius / tile);
  }
  // 옆면: 점마다 바깥쪽 법선 (부드러운 곡면). 윤곽이 있는 (예전 모양) 원기둥은 옆면 세로선을 긋지 않는다
  Look side = look;
  if (look.outline.alpha() != 0) side.outline = look.fill;
  for (int i = 0; i < count; ++i) {
    const auto k = static_cast<std::size_t>(i), n = k + 1;
    Face& f = add_face({bottom[k], bottom[n], top[n], top[k]}, side);
    f.normals = {normal[k], normal[n], normal[n], normal[k]};
    if (textured) f.uvs = {{static_cast<float>(u[k]), static_cast<float>(-half / tile)}, {static_cast<float>(u[n]), static_cast<float>(-half / tile)},
                           {static_cast<float>(u[n]), static_cast<float>(half / tile)}, {static_cast<float>(u[k]), static_cast<float>(half / tile)}};
  }
  // 윗면 · 아랫면
  top.pop_back();
  bottom.pop_back();
  for (const bool upper : {true, false}) {
    Face& f = add_face(upper ? top : bottom, look);
    if (!textured) continue;
    for (int i = 0; i < count; ++i) {
      const double angle = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(count);
      f.uvs.emplace_back(static_cast<float>(radius * std::cos(angle) / tile), static_cast<float>(radius * std::sin(angle) / tile));
    }
  }
}

void Scene::add_sphere_band(const srf_engine::msgs::Transform& transform, double radius, double center_z, double from, double to, int segments, int rings,
                            const Look& look) {
  const int count = smooth(segments);
  const float tile = std::max(1e-3F, look.texture_size);
  const bool textured = !look.texture.empty();
  for (int r = 0; r < rings; ++r) {
    const double lat0 = from + (to - from) * r / rings, lat1 = from + (to - from) * (r + 1) / rings;
    for (int i = 0; i < count; ++i) {
      const double a0 = 2.0 * kPi * i / count, a1 = 2.0 * kPi * (i + 1) / count;
      const auto vertex = [&](double lat, double angle, QVector3D& p, QVector3D& n, QVector2D& uv) {
        const double c = std::cos(lat), x = c * std::cos(angle), y = c * std::sin(angle), z = std::sin(lat);
        p = point(transform, radius * x, radius * y, center_z + radius * z);
        n = direction(transform, x, y, z);
        uv = QVector2D(static_cast<float>(angle * radius / tile), static_cast<float>((center_z + lat * radius) / tile));
      };
      std::array<QVector3D, 4> p, n;
      std::array<QVector2D, 4> uv;
      vertex(lat0, a0, p[0], n[0], uv[0]);
      vertex(lat0, a1, p[1], n[1], uv[1]);
      vertex(lat1, a1, p[2], n[2], uv[2]);
      vertex(lat1, a0, p[3], n[3], uv[3]);
      Face& f = add_face({p.begin(), p.end()}, look);
      f.normals = {n.begin(), n.end()};
      if (textured) f.uvs = {uv.begin(), uv.end()};
    }
  }
}

void Scene::add_decal(const srf_engine::msgs::Transform& transform, double size_x, double size_y, const Look& look) {
  const double hx = size_x / 2.0, hy = size_y / 2.0;
  Face& f = add_face({point(transform, -hx, -hy, 0.0), point(transform, hx, -hy, 0.0), point(transform, hx, hy, 0.0), point(transform, -hx, hy, 0.0)}, look);
  f.uvs = {{0.0F, 0.0F}, {1.0F, 0.0F}, {1.0F, 1.0F}, {0.0F, 1.0F}};
}

std::vector<Face> Scene::mesh_faces() const {
  Scene expanded(std::vector<Wall>{});
  expanded.eye_ = eye_;
  for (const auto& draw : meshes_) {
    expanded.add_mesh(draw.transform, *draw.mesh, Look{draw.fill, QColor(0, 0, 0, 0), draw.texture, draw.texture_size, draw.gloss, draw.emission, draw.metallic});
  }
  return std::move(expanded.faces_);
}

void Scene::add_mesh(const srf_engine::msgs::Transform& transform, const Mesh& mesh, const Look& look) {
  const float tile = std::max(1e-3F, look.texture_size);
  const bool textured = !look.texture.empty();
  std::vector<QVector3D> world(mesh.positions.size()), normal(mesh.normals.size());
  for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
    const auto& p = mesh.positions[i];
    world[i] = point(transform, p[0], p[1], p[2]);
  }
  for (std::size_t i = 0; i < mesh.normals.size(); ++i) {
    const auto& n = mesh.normals[i];
    normal[i] = direction(transform, n[0], n[1], n[2]);
  }
  for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
    const std::uint32_t a = mesh.indices[t], b = mesh.indices[t + 1], c = mesh.indices[t + 2];
    Face& f = add_face({world[a], world[b], world[c]}, look);
    if (normal.size() == world.size()) f.normals = {normal[a], normal[b], normal[c]};
    if (textured && mesh.uvs.size() == world.size()) {
      f.uvs = {QVector2D(mesh.uvs[a][0] / tile, mesh.uvs[a][1] / tile), QVector2D(mesh.uvs[b][0] / tile, mesh.uvs[b][1] / tile),
               QVector2D(mesh.uvs[c][0] / tile, mesh.uvs[c][1] / tile)};
    }
  }
}

void Scene::add_sphere(const srf_engine::msgs::Transform& transform, double radius, int segments, const Look& look) {
  add_sphere_band(transform, radius, 0.0, -kPi / 2.0, kPi / 2.0, segments, smooth(segments) / 2, look);
}

void Scene::add_capsule(const srf_engine::msgs::Transform& transform, double radius, double length, int segments, const Look& look) {
  const double straight = std::max(0.0, length - 2.0 * radius);  // 반구 사이 원기둥 길이
  Look body = look;
  body.outline = QColor(0, 0, 0, 0);
  // 원기둥 옆면만 (윗 · 아랫면은 반구가 덮는다)
  const std::size_t before = faces_.size();
  add_cylinder(transform, radius, straight, segments, body);
  faces_.resize(faces_.size() - 2);  // 마지막 두 면 = 윗 · 아랫면
  (void)before;
  const int rings = smooth(segments) / 4;
  add_sphere_band(transform, radius, straight / 2.0, 0.0, kPi / 2.0, segments, rings, body);
  add_sphere_band(transform, radius, -straight / 2.0, -kPi / 2.0, 0.0, segments, rings, body);
}

}  // namespace srf_simulator
