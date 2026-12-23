#include "srf_simulator/objects/gable_house/gable_house.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

namespace {
constexpr double kEave = 0.1;  // 처마가 벽보다 나오는 길이

// 면 하나 (점 셋 이상 · 볼록 · 순서대로) 를 메시에 넣는다. 법선은 center 에서 바깥 쪽으로 향하게 맞춘다 (감는 순서는 알아서).
//   uv = 지역 m (x + y, z)
void add_face(Mesh& mesh, std::vector<Vec3f> pts, const Vec3f& center) {
  Vec3f n{0, 0, 0}, mid{0, 0, 0};  // Newell 법선
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const Vec3f& p = pts[i];
    const Vec3f& q = pts[(i + 1) % pts.size()];
    n[0] += (p[1] - q[1]) * (p[2] + q[2]);
    n[1] += (p[2] - q[2]) * (p[0] + q[0]);
    n[2] += (p[0] - q[0]) * (p[1] + q[1]);
    for (int k = 0; k < 3; ++k) mid[k] += p[k] / static_cast<double>(pts.size());
  }
  const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  if (len < 1e-12) return;
  for (auto& c : n) c /= len;
  if (n[0] * (mid[0] - center[0]) + n[1] * (mid[1] - center[1]) + n[2] * (mid[2] - center[2]) < 0.0) {
    std::reverse(pts.begin(), pts.end());
    for (auto& c : n) c = -c;
  }
  const auto base = static_cast<std::uint32_t>(mesh.positions.size());
  for (const Vec3f& p : pts) {
    mesh.positions.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
    mesh.normals.push_back({static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])});
    mesh.uvs.push_back({static_cast<float>(p[0] + p[1]), static_cast<float>(p[2])});
  }
  for (std::uint32_t i = 1; i + 1 < pts.size(); ++i) mesh.indices.insert(mesh.indices.end(), {base, base + i, base + i + 1});
}

// 창 하나 (벽에 붙은 판): 가운데 (x, y), 벽 법선 쪽으로 살짝 나온 흰 틀과 파란 유리. horizontal = 벽이 x 방향 (−x · +x 면)
void window(std::vector<SolidPart>& parts, double x, double y, double z0, bool horizontal, Variation& v) {
  const double hw = horizontal ? 0.012 : 0.2, hd = horizontal ? 0.2 : 0.012;  // 틀 반폭 (벽에 나란한 쪽 · 벽에 수직 쪽)
  parts.push_back(box(x, y, hw + 0.02, hd + 0.01, z0, 0.44, {0.95, 0.95, 0.93}, false).with({"plastic_4", 0.3, 0.3}));
  parts.push_back(box(x, y, hw, hd, z0 + 0.04, 0.36, v.shade({0.45, 0.6, 0.72}, 0.05), false).with({"plastic_4", 0.5, 0.8}).rough(roughness::kGlass));
}
}  // namespace

GableHouse::GableHouse(double width, double depth, double wall_height, double rise, unsigned seed)
    : Solid(worn(make_parts(width, depth, wall_height, rise, seed), seed, Wear::architecture()), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> GableHouse::make_parts(double width, double depth, double wall_height, double rise, unsigned seed) {
  Variation v(seed);
  const double hx = width / 2.0, hy = depth / 2.0, hxr = hx + kEave, hyr = hy + kEave, top = wall_height + rise;
  const bool hip = v.pick(2) == 1;                 // 우진 (네 면이 비탈) · 박공 (맞배)
  const bool brick = v.pick(2) == 1;               // 벽돌 벽 · 칠한 벽
  const double door_side = v.pick(2) == 0 ? -1.0 : 1.0;  // 현관 문이 오른쪽 · 왼쪽
  const bool chimney = v.pick(2) == 1, porch = v.pick(2) == 1, shutters = v.pick(2) == 1;
  const Color roof_colors[] = {{1.0, 1.0, 1.0}, {0.75, 0.75, 0.78}, {0.95, 0.85, 0.8}};
  const Color roof_color = v.shade(roof_colors[v.pick(3)], 0.04);
  const Surface wall = brick ? Surface{"brick.png", 0.6, 0.05} : Surface{v.material("plaster", {1, 2, 3, 4}), 2.0, 0.08};
  const Color wall_color = brick ? v.shade({0.95, 0.92, 0.9}, 0.03) : v.shade({0.96, 0.82, 0.66}, 0.05);

  // 벽 (충돌) · 걸레받이 · 지붕 밑 빈 자리 (지붕 상자, 충돌)
  std::vector<SolidPart> parts{box(0, 0, hx, hy, 0.0, wall_height, wall_color).with(wall),
                               box(0, 0, hx + 0.003, hy + 0.003, 0.0, 0.12, {0.45, 0.45, 0.45}, false).with({"concrete_2", 1.0, 0.05}),
                               hidden(box(0, 0, hxr, hyr, wall_height, rise, {0.7, 0.3, 0.25}))};
  // 창: 앞 한 개 (문 반대쪽) · 뒤 둘 · 양옆 하나씩
  const double z0 = wall_height * 0.45, door_x = door_side * 0.45 * hx;
  window(parts, -door_x, -hy - 0.004, z0, false, v);
  window(parts, -0.45 * hx, hy + 0.004, z0, false, v), window(parts, 0.45 * hx, hy + 0.004, z0, false, v);
  window(parts, -hx - 0.004, 0.0, z0, true, v), window(parts, hx + 0.004, 0.0, z0, true, v);
  if (shutters) {  // 덧문: 앞 창 양옆
    for (const double s : {-1.0, 1.0}) parts.push_back(box(-door_x + s * 0.23, -hy - 0.008, 0.025, 0.008, z0, 0.36, {0.2, 0.35, 0.25}, false).with({"plastic_2", 0.3, 0.2}));
  }
  // 현관 문 (앞 · −y) 과 (있으면) 차양 — 문 위 얇은 판 두 기둥
  parts.push_back(box(door_x, -hy - 0.005, 0.12, 0.012, 0.0, 0.3, {0.42, 0.26, 0.16}, false).with({"wood_2", 0.5, 0.2}));
  if (porch) {
    parts.push_back(box(door_x, -hy - 0.05, 0.2, 0.08, 0.36, 0.02, {0.85, 0.85, 0.8}, false).with({"plastic_1", 0.2, 0.4}));
    for (const double s : {-1.0, 1.0}) parts.push_back(cyl(door_x + s * 0.19, -hy - 0.1, 0.015, 0.0, 0.36, {0.85, 0.85, 0.8}, false).rough(roughness::kPaint));
  }
  if (chimney) {  // 굴뚝: 지붕 안에서 솟는다 (지붕 밑은 가려진다)
    parts.push_back(box(0.5 * hx * -door_side, 0.45 * hy, 0.1, 0.1, wall_height, rise + 0.2, {0.7, 0.4, 0.32}, false).with({"brick.png", 0.4, 0.05}));
  }

  // 지붕: 기와 비탈 · (맞배만) 처마 밑 판 · 박공 벽
  const Vec3f center{0, 0, wall_height};
  auto slopes = std::make_shared<Mesh>(), ends = std::make_shared<Mesh>(), gables = std::make_shared<Mesh>();
  const double rx = std::max(0.0, hxr - hyr);  // 우진: 마루 길이 (가로가 세로보다 길면)
  if (hip) {
    add_face(*slopes, {{-hxr, -hyr, wall_height}, {hxr, -hyr, wall_height}, {rx, 0, top}, {-rx, 0, top}}, center);
    add_face(*slopes, {{-hxr, hyr, wall_height}, {hxr, hyr, wall_height}, {rx, 0, top}, {-rx, 0, top}}, center);
    add_face(*slopes, {{-hxr, -hyr, wall_height}, {-hxr, hyr, wall_height}, {-rx, 0, top}}, center);
    add_face(*slopes, {{hxr, -hyr, wall_height}, {hxr, hyr, wall_height}, {rx, 0, top}}, center);
  } else {
    add_face(*slopes, {{-hxr, -hyr, wall_height}, {hxr, -hyr, wall_height}, {hxr, 0, top}, {-hxr, 0, top}}, center);
    add_face(*slopes, {{-hxr, hyr, wall_height}, {hxr, hyr, wall_height}, {hxr, 0, top}, {-hxr, 0, top}}, center);
    add_face(*ends, {{-hxr, -hyr, wall_height}, {-hxr, hyr, wall_height}, {-hxr, 0, top}}, center);
    add_face(*ends, {{hxr, -hyr, wall_height}, {hxr, hyr, wall_height}, {hxr, 0, top}}, center);
    add_face(*gables, {{-hx, -hy, wall_height}, {-hx, hy, wall_height}, {-hx, 0, top}}, center);
    add_face(*gables, {{hx, -hy, wall_height}, {hx, hy, wall_height}, {hx, 0, top}}, center);
  }
  parts.push_back(mesh_part(slopes, 0, 0, 0, roof_color).with({"roof_tile.png", 0.3, 0.1}));
  if (!hip) {
    parts.push_back(mesh_part(ends, 0, 0, 0, {0.85, 0.75, 0.7}).with({"roof_tile.png", 0.3, 0.1}));
    parts.push_back(mesh_part(gables, 0, 0, 0, wall_color).with(wall));
  }
  return parts;
}

}  // namespace srf_simulator
