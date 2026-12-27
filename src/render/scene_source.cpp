#include "srf_simulator/render/scene_source.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <mutex>
#include <tuple>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/render/textures.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/roughness.hpp"

namespace srf_simulator::render {

namespace {
constexpr double kPi = 3.14159265358979323846;

// 상자: 면마다 그림 좌표를 m 단위로 (긴 벽에 그림 한 장이 늘어나지 않게 — uv_scale = 1 / 한 장 크기)
std::shared_ptr<Mesh> metric_box(double sx, double sy, double sz) {
  auto mesh = std::make_shared<Mesh>();
  const double h[3] = {sx / 2, sy / 2, sz / 2};
  for (int axis = 0; axis < 3; ++axis) {
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    for (const double sign : {-1.0, 1.0}) {
      const auto corner = [&](double a, double b) {
        double p[3];
        p[axis] = sign * h[axis], p[u] = a * h[u], p[v] = b * h[v];
        return F3{static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])};
      };
      F3 n{};
      (axis == 0 ? n.x : axis == 1 ? n.y : n.z) = static_cast<float>(sign);
      // 밖에서 볼 때 그림이 똑바로: 옆면은 z 가, 위 · 아랫면은 y 가 그림의 위쪽이다 (그림 좌표는 위가 0)
      const int up = axis == 2 ? 1 : 2, across = 3 - axis - up;
      const double right = axis == 1 ? -sign : sign;
      const auto uv = [&](double a, double b) {
        const double along = across == u ? a : b, above = up == u ? a : b;
        return UV{static_cast<float>((1 + right * along) * h[across]), static_cast<float>((1 - above) * h[up])};
      };
      const std::array<double, 4> as{-1, 1, 1, -1}, bs{-1, -1, 1, 1};
      std::array<int, 4> order{0, 1, 2, 3};
      if (sign < 0) order = {0, 3, 2, 1};  // 바깥을 보게 감는 방향
      const auto k = [&](int i) { return order[static_cast<std::size_t>(i)]; };
      for (const auto& tri : {std::array<int, 3>{0, 1, 2}, std::array<int, 3>{0, 2, 3}}) {
        std::array<F3, 3> p, nn;
        std::array<UV, 3> t;
        for (int j = 0; j < 3; ++j) {
          const auto c = static_cast<std::size_t>(k(tri[static_cast<std::size_t>(j)]));
          p[static_cast<std::size_t>(j)] = corner(as[c], bs[c]);
          nn[static_cast<std::size_t>(j)] = n;
          t[static_cast<std::size_t>(j)] = uv(as[c], bs[c]);
        }
        mesh->add(p, nn, t);
      }
    }
  }
  mesh->finish();
  return mesh;
}

// 코어 메시 (srf_simulator::Mesh — 그림 좌표가 이미 m 단위) → 렌더 메시
std::shared_ptr<Mesh> convert(const srf_simulator::Mesh& in) {
  auto mesh = std::make_shared<Mesh>();
  const auto f3 = [](const std::array<float, 3>& a) { return F3{a[0], a[1], a[2]}; };
  for (std::size_t i = 0; i + 2 < in.indices.size(); i += 3) {
    std::array<F3, 3> p, n;
    std::array<UV, 3> t;
    for (std::size_t j = 0; j < 3; ++j) {
      const auto v = in.indices[i + j];
      p[j] = f3(in.positions[v]);
      n[j] = v < in.normals.size() ? f3(in.normals[v]) : F3{0, 0, 1};
      t[j] = v < in.uvs.size() ? UV{in.uvs[v][0], in.uvs[v][1]} : UV{};
    }
    mesh->add(p, n, t);
  }
  mesh->finish();
  return mesh;
}

// 같은 크기 · 같은 메시는 한 번만 만든다 (장면은 60 Hz 로 다시 채운다).
// ponytail: 캐시를 비우지 않는다 — 물체 모양 수만큼만 자란다. 모양이 끝없이 바뀌는 물체가 생기면 약한 참조로
std::mutex cache_mutex;
std::map<std::tuple<int, double, double, double>, std::shared_ptr<const Mesh>> shape_cache;
std::map<const srf_simulator::Mesh*, std::pair<std::weak_ptr<const srf_simulator::Mesh>, std::shared_ptr<const Mesh>>> mesh_cache;

std::shared_ptr<const Mesh> shape(int kind, double a, double b, double c) {
  std::lock_guard<std::mutex> lock(cache_mutex);
  auto& slot = shape_cache[{kind, a, b, c}];
  if (!slot) {
    switch (kind) {
      case 0: slot = metric_box(a, b, c); break;
      case 1: slot = make_cylinder(a, b, 32); break;
      default: slot = make_lumpy_sphere(a, 0.0, 0, 12, 24); break;
    }
  }
  return slot;
}

std::shared_ptr<const Mesh> shape(const std::shared_ptr<const srf_simulator::Mesh>& in) {
  std::lock_guard<std::mutex> lock(cache_mutex);
  if (const auto it = mesh_cache.find(in.get()); it != mesh_cache.end() && it->second.first.lock() == in) return it->second.second;
  std::erase_if(mesh_cache, [](const auto& entry) { return entry.second.first.expired(); });  // 없어진 메시 (눌린 물건은 눌릴 때마다 새 메시다)
  return (mesh_cache[in.get()] = {in, convert(*in)}).second;
}

// 재질 그림 옆의 노멀 · 거칠기 맵 (같은 이름 + _normal / _rough / _metallic). 없으면 nullptr
std::shared_ptr<const Texture> sibling_map(const std::string& path, const char* suffix) {
  const auto dot = path.find_last_of('.');
  if (dot == std::string::npos || path.empty() || path.front() != '/') return nullptr;
  const std::string sibling = path.substr(0, dot) + suffix + path.substr(dot);
  static std::mutex mutex;
  static std::map<std::string, bool> exists;
  {
    std::lock_guard<std::mutex> lock(mutex);
    auto [it, fresh] = exists.try_emplace(sibling, false);
    if (fresh) it->second = std::filesystem::exists(sibling);
    if (!it->second) return nullptr;
  }
  return textures::get(sibling);
}

// 색만 · 거칠기 하나인 재질 (벽 · 바닥 · 원기둥 물체)
Material matte(Color color, double rough) {
  Material material = solid(color);
  material.roughness = static_cast<float>(rough);
  return material;
}

Pose to_pose(const srf_engine::msgs::Transform& t) {
  const auto& q = t.rotation;
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
  Pose pose = n < 1e-12 ? Pose{} : Pose::axis_angle({q.x / n, q.y / n, q.z / n}, 2.0 * std::atan2(n, q.w));
  pose.t = {t.translation.x, t.translation.y, t.translation.z};
  return pose;
}
}  // namespace

// 그림에 투명한 화소가 있나 (그림마다 한 번 세어 둔다)
static bool has_alpha(const std::shared_ptr<const Texture>& texture) {
  if (!texture) return false;
  static std::mutex mutex;
  static std::map<const Texture*, std::pair<std::weak_ptr<const Texture>, bool>> seen;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = seen.find(texture.get());
  if (it != seen.end() && !it->second.first.expired()) return it->second.second;
  bool any = false;
  for (std::size_t i = 3; i < texture->rgba.size() && !any; i += 4) any = texture->rgba[i] < 250;
  seen[texture.get()] = {texture, any};
  return any;
}

void add_visual_instances(const std::vector<RobotVisual>& visuals, int id, std::vector<Instance>& out, std::vector<Instance>* overhead) {
  for (const auto& v : visuals) {
    Material material;
    material.color = {static_cast<float>(v.color[0]), static_cast<float>(v.color[1]), static_cast<float>(v.color[2])};
    if (!v.texture.empty()) {
      material.texture = v.contrast == 1.0 ? textures::get(v.texture) : textures::contrast(v.texture, static_cast<float>(v.contrast));
      material.normal_map = sibling_map(v.texture, "_normal");
      if (!v.roughness) material.rough_map = sibling_map(v.texture, "_rough");
      if (!v.metallic) material.metallic_map = sibling_map(v.texture, "_metallic");
    }
    if (v.roughness) material.roughness = static_cast<float>(*v.roughness);
    material.metallic = static_cast<float>(v.metallic.value_or(0.0));
    material.specular = static_cast<float>(0.04 + 0.5 * v.gloss);
    material.shininess = static_cast<float>(16.0 + 80.0 * v.gloss);
    material.emissive = static_cast<float>(std::clamp(v.emission, 0.0, 1.0));
    material.opacity = static_cast<float>(std::clamp(v.opacity, 0.0, 1.0));
    if (!v.decal && (v.opacity < 1.0 || has_alpha(material.texture))) {  // 투명 PET · 유리: 섞어 그려 뒤가 비친다 (센서 · 진실 화면도)
      material.blend = Blend::Alpha;
      material.see_through = true;
    }
    const float per_m = static_cast<float>(1.0 / std::max(1e-3, v.texture_size));  // 그림 한 장 = texture_size m
    auto& into = overhead != nullptr && v.overhead ? *overhead : out;
    const Pose pose = to_pose(v.transform);
    const auto push = [&](std::shared_ptr<const Mesh> mesh, Pose at, std::array<float, 2> uv_scale) {
      Instance instance{std::move(mesh), at, material};
      instance.material.uv_scale = uv_scale;
      instance.id = id;
      into.push_back(std::move(instance));
    };
    switch (v.type) {
      case RobotVisualType::Box:
        if (v.decal) {  // 바닥에 곱해 그리는 판 (접촉 그림자): 그림이 판 전체에 한 장
          Instance instance{make_quad(v.size[0], v.size[1]), pose, material};
          instance.material.blend = Blend::Multiply;
          into.push_back(std::move(instance));
        } else {
          push(shape(0, v.size[0], v.size[1], v.size[2]), pose, {per_m, per_m});
        }
        break;
      case RobotVisualType::Cylinder:  // 옆면 u = 둘레 한 바퀴 0..1, v = 길이 0..1
        push(shape(1, v.radius, v.length, 0), pose, {static_cast<float>(2 * kPi * v.radius) * per_m, static_cast<float>(v.length) * per_m});
        break;
      case RobotVisualType::Sphere:
        push(shape(2, v.radius, 0, 0), pose, {static_cast<float>(2 * kPi * v.radius) * per_m, static_cast<float>(kPi * v.radius) * per_m});
        break;
      case RobotVisualType::Capsule: {  // 원기둥 + 양 끝 반구
        const double body = std::max(0.0, v.length - 2 * v.radius);
        push(shape(1, v.radius, body, 0), pose, {static_cast<float>(2 * kPi * v.radius) * per_m, static_cast<float>(body) * per_m});
        for (const double end : {-body / 2, body / 2}) {
          push(shape(2, v.radius, 0, 0), pose * Pose::translation(0, 0, end),
               {static_cast<float>(2 * kPi * v.radius) * per_m, static_cast<float>(kPi * v.radius) * per_m});
        }
        break;
      }
      case RobotVisualType::Mesh:
        if (v.mesh) push(shape(v.mesh), pose, {per_m, per_m});
        break;
    }
  }
}

void add_basic_world_instances(const World& world, std::vector<Instance>& out, std::vector<Instance>* overhead) {
  for (const auto& wall : world.walls()) {
    if (wall.mesh) {
      out.push_back({shape(wall.mesh), Pose::translation(wall.center_x, wall.center_y, 0.0) * Pose::yaw(wall.yaw), matte({0.85F, 0.84F, 0.80F}, roughness::kPaint)});
      continue;
    }
    out.push_back({make_box(wall.half_x * 2, wall.half_y * 2, wall.height), Pose::translation(wall.center_x, wall.center_y, wall.height / 2) * Pose::yaw(wall.yaw),
                   matte({0.85F, 0.84F, 0.80F}, roughness::kPaint)});
  }
  out.push_back({shape(0, 100.0, 100.0, 0.01), Pose::translation(0, 0, -0.005), matte({0.66F, 0.66F, 0.68F}, roughness::kConcrete)});
  std::vector<RobotVisual> visuals;
  const auto& objects = world.objects();
  for (std::size_t i = 0; i < objects.size(); ++i) {
    const auto& object = objects[i];
    if (!object || dynamic_cast<const SimulatorRobot*>(object.get()) != nullptr) continue;
    const int id = object->is_static ? -1 : static_cast<int>(i) + 1;
    visuals.clear();
    object->visuals(visuals);
    if (!visuals.empty()) {
      add_visual_instances(visuals, id, out, overhead);
      continue;
    }
    if (object->radius <= 0.0 || object->height <= 0.0 || object->sides <= 0) continue;
    Instance instance{make_cylinder(object->radius, object->height, object->sides >= 3 ? object->sides : 32),
                      Pose::translation(object->pose.x, object->pose.y, object->z + object->height / 2) * Pose::yaw(object->pose.theta),
                      matte({static_cast<float>(object->color[0]), static_cast<float>(object->color[1]), static_cast<float>(object->color[2])}, roughness::kPlastic)};
    instance.id = id;
    out.push_back(instance);
  }
}

}  // namespace srf_simulator::render
