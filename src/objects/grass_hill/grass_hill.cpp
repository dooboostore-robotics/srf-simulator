#include "srf_simulator/objects/grass_hill/grass_hill.hpp"

#include <algorithm>
#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

namespace {
constexpr double kSigma = 0.4;  // 언덕 옆모양 (가우스) 의 넓이 (밑 반지름 비율)
constexpr double kPi = 3.14159265358979323846;

// 가우스 언덕의 높이 (중심에서 거리 d, 밑 반지름 R, 꼭대기 H): 가장자리에서 0
double dome_height(double d, double R, double H) {
  const double edge = std::exp(-1.0 / (2 * kSigma * kSigma));
  const double g = (std::exp(-(d / R) * (d / R) / (2 * kSigma * kSigma)) - edge) / (1.0 - edge);
  return H * std::max(0.0, g);
}

// 언덕 옆모양 (회전체 프로필): 가장자리 (r = R) 에서 꼭대기 (r = 0) 까지 — 꼭대기는 정확히 H
std::shared_ptr<const Mesh> dome_mesh(double R, double H) {
  constexpr int kSteps = 24;
  std::vector<Vec2f> profile;
  for (int i = 0; i <= kSteps; ++i) {
    const double r = R * (1.0 - static_cast<double>(i) / kSteps);
    profile.push_back({r, dome_height(r, R, H)});
  }
  profile.back()[1] = H;
  return lathe(profile, 40);
}

// 메시를 y 방향으로 sy 배 (타원 언덕) — 법선도 같이 (y 를 1/sy 로, 다시 정규화)
std::shared_ptr<const Mesh> stretch_y(const Mesh& mesh, double sy) {
  auto out = std::make_shared<Mesh>(mesh);
  for (auto& p : out->positions) p[1] = static_cast<float>(p[1] * sy);
  for (auto& n : out->normals) {
    const double ny = n[1] / sy, len = std::sqrt(n[0] * n[0] + ny * ny + n[2] * n[2]);
    n = {static_cast<float>(n[0] / len), static_cast<float>(ny / len), static_cast<float>(n[2] / len)};
  }
  return out;
}

// 풀 색 (seed 로 조금)
Color grass_color(Variation& v) { return v.shade({0.35, 0.6, 0.3}, 0.06); }
}  // namespace

GrassHill::GrassHill(double radius, double height, unsigned seed) : Solid(make_parts(radius, height, seed), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> GrassHill::make_parts(double radius, double height_param, unsigned seed) {
  Variation v(seed);
  const int kind = v.pick(4);
  const double height = height_param * v.uniform(0.8, 1.0);  // 높이도 seed 마다
  const Color green = grass_color(v);
  const Color rock_color = v.shade({0.5, 0.5, 0.48}, 0.05);
  std::vector<SolidPart> parts;
  if (kind == 0 || kind == 3) {  // 둥근 언덕 (3: 바위 · 덤불 얹음)
    parts.push_back(mesh_part(dome_mesh(radius, height), 0, 0, 0, green).with({"grass.png", 0.5, 0.0}));
    parts.push_back(hidden(cyl(0, 0, radius, 0.0, height, green)));
    if (kind == 3) {
      for (int i = 0, n = 2 + v.pick(3); i < n; ++i) {  // 바위 두 · 세 · 넷 (비탈에)
        const double d = radius * v.uniform(0.35, 0.7), a = v.uniform(0.0, 2.0 * kPi);
        const double r = radius * v.uniform(0.07, 0.11);
        parts.push_back(mesh_part(lumpy_sphere(r, 0.3, seed + 7u * static_cast<unsigned>(i)), d * std::cos(a), d * std::sin(a), dome_height(d, radius, height) + r * 0.4, rock_color).rough(roughness::kConcrete));
      }
    }
    if (kind == 3) {  // 덤불 둘 (가장자리)
      for (int i = 0, n = 1 + v.pick(3); i < n; ++i) {
        const double d = radius * v.uniform(0.6, 0.85), a = v.uniform(0.0, 2.0 * kPi), r = radius * 0.16;
        parts.push_back(mesh_part(lumpy_sphere(r, 0.2, seed + 11u * static_cast<unsigned>(i)), d * std::cos(a), d * std::sin(a), dome_height(d, radius, height) + r * 0.5, v.shade({0.3, 0.55, 0.28}, 0.05)).rough(roughness::kLeaf));
      }
    }
  } else if (kind == 1) {  // 두 봉우리: 밑 반지름 0.58 R 짜리 둘 (가운데서 ±0.42 R)
    const double r = 0.58 * radius, h = height * v.uniform(0.85, 1.0);
    for (const double sx : {-1.0, 1.0}) {
      parts.push_back(mesh_part(dome_mesh(r, h), sx * 0.42 * radius, 0, 0, green).with({"grass.png", 0.5, 0.0}));
      parts.push_back(hidden(cyl(sx * 0.42 * radius, 0, r, 0.0, h, green)));
    }
  } else {  // 길쭉한 언덕 (타원: x 반지름 R · y 반지름 0.6 R) — 몸은 원기둥 셋 (x 방향으로 늘어선)
    const double sy = 0.6;
    parts.push_back(mesh_part(stretch_y(*dome_mesh(radius, height), sy), 0, 0, 0, green).with({"grass.png", 0.5, 0.0}));
    for (const double x : {-0.4 * radius, 0.0, 0.4 * radius}) parts.push_back(hidden(cyl(x, 0, sy * radius, 0.0, height, green)));
  }
  return parts;
}

}  // namespace srf_simulator
