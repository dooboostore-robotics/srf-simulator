#include "srf_simulator/objects/gable_house/gable_house.hpp"

#include <cmath>
#include <cstdint>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

namespace {
constexpr double kEave = 0.1;  // 처마가 벽보다 나오는 길이

// 메시 한 장 (점 넷 · 반시계 · 법선 n) 과 삼각형 (점 셋) 을 넣는다 — uv = 지역 m (x + y, z)
void add_quad(Mesh& mesh, const Vec3f& a, const Vec3f& b, const Vec3f& c, const Vec3f& d, const Vec3f& n) {
  const auto base = static_cast<std::uint32_t>(mesh.positions.size());
  for (const Vec3f& p : {a, b, c, d}) {
    mesh.positions.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
    mesh.normals.push_back({static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])});
    mesh.uvs.push_back({static_cast<float>(p[0] + p[1]), static_cast<float>(p[2])});
  }
  mesh.indices.insert(mesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
}
void add_tri(Mesh& mesh, const Vec3f& a, const Vec3f& b, const Vec3f& c, const Vec3f& n) {
  const auto base = static_cast<std::uint32_t>(mesh.positions.size());
  for (const Vec3f& p : {a, b, c}) {
    mesh.positions.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
    mesh.normals.push_back({static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])});
    mesh.uvs.push_back({static_cast<float>(p[0] + p[1]), static_cast<float>(p[2])});
  }
  mesh.indices.insert(mesh.indices.end(), {base, base + 1, base + 2});
}
// 창 하나 (벽에 붙은 판): 가운데 (x, y), 벽 법선 쪽으로 살짝 나온 흰 틀과 파란 유리. horizontal = 벽이 x 방향 (−x · +x 면)
void window(std::vector<SolidPart>& parts, double x, double y, double z0, bool horizontal, Variation& v) {
  const double hw = horizontal ? 0.012 : 0.2, hd = horizontal ? 0.2 : 0.012;  // 틀 반폭 (벽에 나란한 쪽 · 벽에 수직 쪽)
  parts.push_back(box(x, y, hw + 0.02, hd + 0.01, z0, 0.44, {0.95, 0.95, 0.93}, false).with({"plastic_4", 0.3, 0.3}));
  parts.push_back(box(x, y, hw, hd, z0 + 0.04, 0.36, v.shade({0.45, 0.6, 0.72}, 0.05), false).with({"plastic_4", 0.5, 0.8}));
}
}  // namespace

GableHouse::GableHouse(double width, double depth, double wall_height, double rise, unsigned seed)
    : Solid(worn(make_parts(width, depth, wall_height, rise, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> GableHouse::make_parts(double width, double depth, double wall_height, double rise, unsigned seed) {
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0, hxr = hx + kEave, hyr = hy + kEave, top = wall_height + rise;
  const auto plaster = v.material("plaster", {1, 2, 3, 4});
  // 벽 (충돌) · 걸레받이 · 지붕 밑 빈 자리 (지붕 상자, 충돌)
  std::vector<SolidPart> parts{box(0, 0, hx, hy, 0.0, wall_height, v.shade({0.96, 0.82, 0.66}, 0.05)).with({plaster, 2.0, 0.08}),
                               box(0, 0, hx + 0.003, hy + 0.003, 0.0, 0.12, {0.45, 0.45, 0.45}, false).with({"concrete_2", 1.0, 0.05}),
                               hidden(box(0, 0, hxr, hyr, wall_height, rise, {0.7, 0.3, 0.25}))};
  // 창: 앞 · 뒤 (±y) 둘씩, 양옆 (±x) 하나씩 — seed 로 위치가 조금 다르다
  const double z0 = wall_height * 0.45;
  window(parts, -hx * 0.5, -hy - 0.004, z0, false, v), window(parts, hx * 0.5, -hy - 0.004, z0, false, v);
  window(parts, -hx * 0.45, hy + 0.004, z0, false, v), window(parts, hx * 0.45, hy + 0.004, z0, false, v);
  window(parts, -hx - 0.004, 0.0, z0, true, v), window(parts, hx + 0.004, 0.0, z0, true, v);
  // 현관 문 (앞 · −y, 가운데 오른쪽)
  parts.push_back(box(hx * 0.2, -hy - 0.005, 0.12, 0.012, 0.0, 0.3, {0.42, 0.26, 0.16}, false).with({"wood_2", 0.5, 0.2}));
  // 지붕: 비탈 둘 (기와) · 양끝 박공 판 (기와 쪽 — 처마 밑 옆면) · 박공 벽 둘 (칠한 벽)
  auto slopes = std::make_shared<Mesh>(), ends = std::make_shared<Mesh>(), gables = std::make_shared<Mesh>();
  const double len = std::sqrt(hyr * hyr + rise * rise);
  add_quad(*slopes, {-hxr, -hyr, wall_height}, {hxr, -hyr, wall_height}, {hxr, 0, top}, {-hxr, 0, top}, {0, -rise / len, hyr / len});
  add_quad(*slopes, {hxr, hyr, wall_height}, {-hxr, hyr, wall_height}, {-hxr, 0, top}, {hxr, 0, top}, {0, rise / len, hyr / len});
  add_tri(*ends, {-hxr, -hyr, wall_height}, {-hxr, hyr, wall_height}, {-hxr, 0, top}, {-1, 0, 0});
  add_tri(*ends, {hxr, hyr, wall_height}, {hxr, -hyr, wall_height}, {hxr, 0, top}, {1, 0, 0});
  add_tri(*gables, {-hx, -hy, wall_height}, {-hx, hy, wall_height}, {-hx, 0, top}, {-1, 0, 0});
  add_tri(*gables, {hx, hy, wall_height}, {hx, -hy, wall_height}, {hx, 0, top}, {1, 0, 0});
  parts.push_back(mesh_part(slopes, 0, 0, 0, v.shade({1.0, 1.0, 1.0}, 0.05)).with({"roof_tile.png", 0.3, 0.1}));
  parts.push_back(mesh_part(ends, 0, 0, 0, {0.85, 0.75, 0.7}).with({"roof_tile.png", 0.3, 0.1}));
  parts.push_back(mesh_part(gables, 0, 0, 0, v.shade({0.96, 0.9, 0.8}, 0.04)).with({plaster, 2.0, 0.08}));
  return parts;
}

}  // namespace srf_simulator
