#include "srf_simulator/objects/ramp/ramp.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

namespace {
Vec3f sub(Vec3f a, Vec3f b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

// 면 하나 (볼록 · 순서대로 점 셋 이상) 를 메시에 넣는다. 법선은 center 에서 바깥으로 향하게 (감는 순서는 알아서). uv = 지역 m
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
  const Vec3f out = sub(mid, center);
  if (n[0] * out[0] + n[1] * out[1] + n[2] * out[2] < 0.0) {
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
}  // namespace

Ramp::Ramp(double length, double width, double height, unsigned seed) : Solid(make_parts(length, width, height, seed), 0.0) {
  contact_shadow_ = ContactShadow::Edge;
}

std::vector<SolidPart> Ramp::make_parts(double length, double width, double height, unsigned seed) {
  Variation v(seed);
  const int kind = v.pick(4);
  const double len = length * v.uniform(0.8, 1.0);  // 길이도 seed 마다 (경사가 짧거나 길다)
  const double hl = len / 2.0, hw = width / 2.0;
  const Color body = v.shade({1.0, 1.0, 1.0}, 0.03), frame{0.9, 0.8, 0.2};
  const Vec3f center{0, 0, height / 3.0};
  auto mesh = std::make_shared<Mesh>();
  std::vector<SolidPart> parts;
  if (kind == 2) {  // 과속 방지턱: 사다리꼴 옆모양 (양쪽 경사 · 가운데 평평), 폭은 전체
    const double s = std::min(0.3 * len, hl);  // 경사 한쪽 가로 길이
    add_face(*mesh, {{-hl, -hw, 0}, {-hl, hw, 0}, {-hl + s, hw, height}, {-hl + s, -hw, height}}, center);  // 왼쪽 경사
    add_face(*mesh, {{hl, -hw, 0}, {hl - s, -hw, height}, {hl - s, hw, height}, {hl, hw, 0}}, center);    // 오른쪽 경사
    add_face(*mesh, {{-hl + s, -hw, height}, {-hl + s, hw, height}, {hl - s, hw, height}, {hl - s, -hw, height}}, center);  // 윗면
    add_face(*mesh, {{-hl, -hw, 0}, {-hl + s, -hw, height}, {hl - s, -hw, height}, {hl, -hw, 0}}, center);  // 앞 옆면
    add_face(*mesh, {{-hl, hw, 0}, {hl, hw, 0}, {hl - s, hw, height}, {-hl + s, hw, height}}, center);      // 뒤 옆면
  } else {  // 쐐기: 높은 쪽 (x = +hl) 이 높이 height, 비탈은 위로
    add_face(*mesh, {{-hl, -hw, 0}, {hl, -hw, height}, {hl, hw, height}, {-hl, hw, 0}}, center);  // 비탈
    add_face(*mesh, {{hl, -hw, 0}, {hl, hw, 0}, {hl, hw, height}, {hl, -hw, height}}, center);    // 높은 쪽 면
    add_face(*mesh, {{-hl, -hw, 0}, {hl, -hw, 0}, {hl, -hw, height}}, center);                    // 앞 옆면 (y = -hw)
    add_face(*mesh, {{-hl, hw, 0}, {hl, hw, height}, {hl, hw, 0}}, center);                       // 뒤 옆면 (y = +hw)
  }
  parts.push_back(mesh_part(mesh, 0, 0, 0, body).with({"hazard.png", 0.1, 0.1}).rough(roughness::kPaint));
  // 바퀴가 부딪히는 몸: 높이 height 짜리 상자 (월드의 턱과 같다 — 경사 위에 올라가는 게 아니라 넘지 못하는 턱)
  parts.push_back(hidden(box(0, 0, hl, hw, 0.0, height, frame)));
  if (kind == 1) {  // 난간: 양옆 기둥 둘 · 난간 (그림만)
    for (const double sy : {-1.0, 1.0}) {
      const double y = sy * (hw + 0.02);
      parts.push_back(lying(SolidShape::Cylinder, 0, y, height + 0.2, 0.012, len, 0.0, frame, false).rough(roughness::kPaint));
      for (const double sx : {-1.0, 1.0}) parts.push_back(cyl(sx * (hl - 0.02), y, 0.012, 0.0, height + 0.2, frame, false).rough(roughness::kPaint));
    }
  } else if (kind == 3) {  // 양옆 콘크리트 벽: 쐐기 옆모양 그대로 (바깥으로 8 mm, 그림만)
    auto cheeks = std::make_shared<Mesh>();
    for (const double sy : {-1.0, 1.0}) {
      const double y = sy * (hw + 0.008);
      add_face(*cheeks, {{-hl, y, 0}, {hl, y, 0}, {hl, y, height}}, Vec3f{0, y * 0.5, height / 3.0});
    }
    parts.push_back(mesh_part(cheeks, 0, 0, 0, {0.6, 0.6, 0.6}).with({"concrete_2", 1.0, 0.05}));
  }
  return parts;
}

}  // namespace srf_simulator
