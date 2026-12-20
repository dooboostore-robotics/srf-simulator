#pragma once
// 메시를 손으로 쌓는 도우미: 사각형 한 장 · 축 맞춤 상자 (천장 격자 · 마루 판자 · 카펫 결 · 띠 같은 납작하고 많은 조각).
//   사각형은 p0 → p1 → p2 → p3 순서 (법선 쪽에서 보면 반시계). uv 는 p0 · p1 · p2 · p3 에 (u0,v0) (u1,v0) (u1,v1) (u0,v1) 을 준다.
#include <array>
#include <cstdint>

#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

using Point3f = std::array<float, 3>;

inline void add_quad(Mesh& mesh, const Point3f& p0, const Point3f& p1, const Point3f& p2, const Point3f& p3, const Point3f& n, float u0 = 0.0F,
                     float v0 = 0.0F, float u1 = 1.0F, float v1 = 1.0F) {
  const auto base = static_cast<std::uint32_t>(mesh.positions.size());
  mesh.positions.insert(mesh.positions.end(), {p0, p1, p2, p3});
  mesh.normals.insert(mesh.normals.end(), {n, n, n, n});
  mesh.uvs.insert(mesh.uvs.end(), {std::array<float, 2>{u0, v0}, std::array<float, 2>{u1, v0}, std::array<float, 2>{u1, v1}, std::array<float, 2>{u0, v1}});
  mesh.indices.insert(mesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
}

// 축 맞춤 상자 (x0..x1 · y0..y1 · z0..z1), 여섯 면 (면마다 그림 0..1)
inline void add_box(Mesh& mesh, float x0, float x1, float y0, float y1, float z0, float z1) {
  add_quad(mesh, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}, {0, 0, 1});
  add_quad(mesh, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}, {0, 0, -1});
  add_quad(mesh, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}, {1, 0, 0});
  add_quad(mesh, {x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}, {-1, 0, 0});
  add_quad(mesh, {x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {0, 1, 0});
  add_quad(mesh, {x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}, {0, -1, 0});
}

}  // namespace srf_simulator
