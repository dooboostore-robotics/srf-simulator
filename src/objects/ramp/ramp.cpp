#include "srf_simulator/objects/ramp/ramp.hpp"

#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

namespace {
// 사각형 한 장 (a b c d 반시계 · 법선 n) 을 메시에 넣는다 (두 삼각형). uv = 지역 m
void add_quad(Mesh& mesh, const Vec3f& a, const Vec3f& b, const Vec3f& c, const Vec3f& d, const Vec3f& n) {
  const auto base = static_cast<std::uint32_t>(mesh.positions.size());
  for (const Vec3f& p : {a, b, c, d}) {
    mesh.positions.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
    mesh.normals.push_back({static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])});
    mesh.uvs.push_back({static_cast<float>(p[0] + p[1]), static_cast<float>(p[2])});
  }
  mesh.indices.insert(mesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
}
}  // namespace

Ramp::Ramp(double length, double width, double height, unsigned seed) : Solid(make_parts(length, width, height, seed), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> Ramp::make_parts(double length, double width, double height, unsigned seed) {
  Variation v(seed);
  const double hl = length / 2.0, hw = width / 2.0;
  // 쐐기: 바닥 (z = 0) · 왼쪽 면 (x = -hl) 은 없고, 오른쪽 면 (x = hl) 은 높이 height 까지, 비탈 (바닥 -hl → 높이 hl) 은 위쪽
  auto wedge = std::make_shared<Mesh>();
  const Vec3f a{-hl, -hw, 0}, b{hl, -hw, 0}, c{hl, -hw, height}, a2{-hl, hw, 0}, b2{hl, hw, 0}, c2{hl, hw, height};
  add_quad(*wedge, a, b, b2, a2, {0, 0, -1});                        // 바닥
  const double slope_len = std::sqrt(length * length + height * height);
  add_quad(*wedge, a, a2, c2, c, {-height / slope_len, 0, length / slope_len});  // 비탈 (x 로 올라간다)
  add_quad(*wedge, b, c, c2, b2, {1, 0, 0});                         // 높은 쪽 면
  // 옆면 (y = ±hw) 은 삼각형 — 사각형 둘로 나눠 한 바퀴 채운다 (아래 · 비탈 · 높은 쪽 사이)
  add_quad(*wedge, a, c, b, b, {0, -1, 0});                          // 임시 자리 (아래 줄에서 바로잡는다)
  wedge->positions.resize(wedge->positions.size() - 4), wedge->normals.resize(wedge->normals.size() - 4), wedge->uvs.resize(wedge->uvs.size() - 4);
  wedge->indices.resize(wedge->indices.size() - 6);
  const auto tri = [&](Vec3f p, Vec3f q, Vec3f r, Vec3f n) {
    const auto base = static_cast<std::uint32_t>(wedge->positions.size());
    for (const Vec3f& s : {p, q, r}) {
      wedge->positions.push_back({static_cast<float>(s[0]), static_cast<float>(s[1]), static_cast<float>(s[2])});
      wedge->normals.push_back({static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])});
      wedge->uvs.push_back({static_cast<float>(s[0] + s[1]), static_cast<float>(s[2])});
    }
    wedge->indices.insert(wedge->indices.end(), {base, base + 1, base + 2});
  };
  tri(a, b, c, {0, -1, 0});   // 앞 옆면 (y = -hw)
  tri(a2, c2, b2, {0, 1, 0});  // 뒤 옆면 (y = +hw)
  return {mesh_part(wedge, 0, 0, 0, v.shade({1.0, 1.0, 1.0}, 0.03)).with({"hazard.png", 0.1, 0.1}),
          hidden(box(0, 0, hl, hw, 0.0, height, {0.9, 0.8, 0.2}))};
}

}  // namespace srf_simulator
