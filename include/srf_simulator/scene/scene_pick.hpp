#pragma once
// 진실 화면 (GPU · CPU) 에서 Ctrl+마우스로 물체를 집어 고칠 때 쓰는 계산. 물체는 렌더 인스턴스의 id (≥ 1) 로 안다
//   (한 물체가 여러 부품으로 그려지면 같은 id 를 준다 — 부품 자리를 평균해 물체 가운데로 삼는다).
#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"

namespace srf_simulator {

struct SceneHit {
  int id = 0;
  double x = 0.0, y = 0.0, z = 0.0;  // 물체 자리 (z = 바닥에서 아래면 높이)
};

// 월드 점 → 화면 화소 (카메라 앞이 아니면 nullopt)
inline std::optional<std::pair<double, double>> project_point(const render::Camera& camera, const render::Vec3& world) {
  const render::Vec3 p = camera.world_from_optical.inverse().apply(world);
  if (p.z <= camera.near) return std::nullopt;
  return std::pair<double, double>{camera.fx * p.x / p.z + camera.cx, camera.fy * p.y / p.z + camera.cy};
}

// 화소 → 바닥 (z=0) 위의 월드 점 (하늘을 보면 nullopt)
inline std::optional<std::pair<double, double>> ground_point(const render::Camera& camera, double px, double py) {
  const render::Vec3 d = camera.world_from_optical.rotate({(px - camera.cx) / camera.fx, (py - camera.cy) / camera.fy, 1.0});
  const render::Vec3 o = camera.world_from_optical.t;
  if (d.z >= -1e-6) return std::nullopt;
  const double t = -o.z / d.z;
  return std::pair<double, double>{o.x + d.x * t, o.y + d.y * t};
}

// 화소 → 높이 z 인 수평면 위의 월드 점 (그 면을 못 보면 nullopt): 물체를 잡은 높이에서 끌 때 쓴다
inline std::optional<std::pair<double, double>> plane_point(const render::Camera& camera, double px, double py, double z) {
  const render::Vec3 d = camera.world_from_optical.rotate({(px - camera.cx) / camera.fx, (py - camera.cy) / camera.fy, 1.0});
  const render::Vec3 o = camera.world_from_optical.t;
  if (std::fabs(d.z) < 1e-6) return std::nullopt;
  const double t = (z - o.z) / d.z;
  if (t <= 0.0) return std::nullopt;
  return std::pair<double, double>{o.x + d.x * t, o.y + d.y * t};
}

// 화소에 보이는 면 (id ≥ 1 인 것 가운데 가장 가까운 삼각형): 그 id 와 맞은 자리
inline std::optional<std::pair<int, render::Vec3>> pick_surface(const std::vector<render::Instance>& instances, const render::Camera& camera, double px, double py) {
  const render::Vec3 eye = camera.world_from_optical.t;
  const render::Vec3 ray = camera.world_from_optical.rotate({(px - camera.cx) / camera.fx, (py - camera.cy) / camera.fy, 1.0});
  const auto dot = [](const render::Vec3& a, const render::Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
  const auto cross = [](const render::Vec3& a, const render::Vec3& b) { return render::Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; };
  std::optional<std::pair<int, render::Vec3>> best;
  double nearest = 1e9;
  for (const auto& instance : instances) {
    if (instance.id < 1 || !instance.mesh || instance.material.blend == render::Blend::Multiply) continue;
    const render::Pose local = instance.pose.inverse();
    const render::Vec3 o = local.apply(eye), d = local.rotate(ray);
    const double along = -dot(o, d) / dot(d, d);
    const render::Vec3 closest{o.x + d.x * along, o.y + d.y * along, o.z + d.z * along};
    if (dot(closest, closest) > instance.mesh->radius * instance.mesh->radius * 1.0001) continue;
    for (const auto& p : instance.mesh->positions) {  // Möller–Trumbore
      const render::Vec3 a{p[0].x, p[0].y, p[0].z}, ab{p[1].x - a.x, p[1].y - a.y, p[1].z - a.z}, ac{p[2].x - a.x, p[2].y - a.y, p[2].z - a.z};
      const render::Vec3 h = cross(d, ac), s{o.x - a.x, o.y - a.y, o.z - a.z}, q = cross(s, ab);
      const double det = dot(ab, h);
      if (std::fabs(det) < 1e-15) continue;
      const double u = dot(s, h) / det, v = dot(d, q) / det, t = dot(ac, q) / det;
      if (u < 0.0 || v < 0.0 || u + v > 1.0 || t <= 0.0 || t >= nearest) continue;
      nearest = t;
      best = {instance.id, {eye.x + ray.x * t, eye.y + ray.y * t, eye.z + ray.z * t}};
    }
  }
  return best;
}

// 클릭한 화소 가까이 보이는 물체 (가장 가까운 것). 집히는 거리 = 36 화소와 그 물체가 화면에서 차지하는 반지름 중 큰 것 (큰 상자는 넓게)
inline std::optional<SceneHit> pick_object(const std::vector<render::Instance>& instances, const render::Camera& camera, double px, double py) {
  struct Sum {
    double x = 0.0, y = 0.0, z = 0.0, z_min = 1e9, radius = 0.0;
    int n = 0;
  };
  std::vector<std::pair<int, Sum>> sums;
  for (const auto& instance : instances) {
    if (instance.id < 1) continue;
    auto it = std::find_if(sums.begin(), sums.end(), [&](const auto& s) { return s.first == instance.id; });
    if (it == sums.end()) {
      sums.emplace_back(instance.id, Sum{});
      it = sums.end() - 1;
    }
    it->second.x += instance.pose.t.x;
    it->second.y += instance.pose.t.y;
    it->second.z += instance.pose.t.z;
    it->second.z_min = std::min(it->second.z_min, instance.pose.t.z);
    if (instance.mesh) it->second.radius = std::max(it->second.radius, instance.mesh->radius);
    ++it->second.n;
  }
  std::optional<SceneHit> best;
  double best_distance = 1e9;
  for (const auto& [id, sum] : sums) {
    const double cx = sum.x / sum.n, cy = sum.y / sum.n, cz = std::max(sum.z / sum.n, 0.03);
    const auto screen = project_point(camera, {cx, cy, cz});
    if (!screen) continue;
    const auto edge = project_point(camera, {cx, cy, cz + sum.radius});
    const double radius_px = edge ? std::abs(edge->second - screen->second) : 0.0;
    const double d = std::hypot(screen->first - px, screen->second - py);
    const double limit = std::max(36.0, radius_px);
    if (d < limit && d < best_distance) {
      best_distance = d;
      best = SceneHit{id, cx, cy, std::max(0.0, sum.z_min)};
    }
  }
  return best;
}

// 위아래 끌기: 물체 자리의 1 m 높이가 화면에서 몇 화소인지로 화면 위로 끈 만큼을 높이로 바꾼다
inline double pixels_per_meter_up(const render::Camera& camera, double x, double y, double z) {
  const auto a = project_point(camera, {x, y, z}), b = project_point(camera, {x, y, z + 1.0});
  return a && b ? std::max(1.0, std::abs(a->second - b->second)) : 300.0;
}

}  // namespace srf_simulator
