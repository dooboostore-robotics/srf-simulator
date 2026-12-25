#pragma once
// 화분 · 식물 부품 (화분 · 화분 식물 · 올리브 나무 가 같이 쓴다). seed 로 모양 · 재질 · 식물 종류를 고른다.
#include <algorithm>
#include <cmath>
#include <vector>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

// 화분: 바닥 반지름 r · 높이 h (가운데 원점 아님, 바닥 z = 0). 모양 4 가지 (항아리 · 원통 · 사각 · 낮은 그릇), 재질 3 가지 (테라코타 · 플라스틱 · 콘크리트).
//   soil_z 는 흙 윗면 (식물이 나오는 자리). 충돌은 화분 바깥 모양 하나 (보이지 않는 원기둥 · 상자)
inline std::vector<SolidPart> make_pot(Variation& v, double r, double h, double& soil_z) {
  const int shape = v.pick(4), material = v.pick(3);
  std::vector<SolidPart> parts;
  Color color{0.72, 0.38, 0.24};
  Surface surface{"terracotta", 0.35, 0.1};
  if (material == 1) {  // 플라스틱: 흰 · 파랑 · 초록 중 하나
    const Color plastic[] = {{0.92, 0.92, 0.9}, {0.2, 0.42, 0.7}, {0.3, 0.55, 0.3}};
    color = v.shade(plastic[v.pick(3)], 0.05);
    surface = {"plastic", 0.3, 0.2};
  } else if (material == 2) {  // 콘크리트 (회색 · 바랜 자국)
    color = v.shade({0.6, 0.6, 0.58}, 0.08);
    surface = {v.material("concrete", {1, 2, 3}), 0.4, 0.1};
  } else {
    color = v.shade(color, 0.08);
  }
  if (shape == 2) {  // 사각 화분: 상자 (윗면이 흙 자리)
    const double half = 0.8 * r;
    parts.push_back(mesh_part(srf_simulator::rounded_box(half, half, h / 2.0, 0.02, 2), 0, 0, h / 2.0, color).with(surface));
    parts.push_back(hidden(box(0, 0, half, half, 0.0, h, color)));
    soil_z = h;
    fittings::Pile lip;  // 윗 테두리
    for (const double side : {-1.0, 1.0}) lip.add(rounded_box(half + 0.004, 0.012, 0.014, 0.004, 1), 0, side * (half - 0.008), h - 0.004).add(rounded_box(0.012, half + 0.004, 0.014, 0.004, 1), side * (half - 0.008), 0, h - 0.004);
    parts.push_back(lip.part(color, surface));
    parts.push_back(box(0, 0, half - 0.012, half - 0.012, h - 0.002, 0.004, {0.3, 0.21, 0.15}, false).with({"soil", 0.25, 0.0}));  // 흙
    return parts;
  }
  // 둥근 화분: 옆 모양 (바닥 · 윗 반지름, 높이) 을 돌려 만든다. 그릇은 낮고 넓다
  double bottom = 0.72 * r, top = 0.9 * r, height = h;
  if (shape == 1) bottom = top = 0.88 * r;
  if (shape == 3) {
    bottom = 0.55 * r;
    top = r;
    height = 0.6 * h;
  }
  soil_z = height * 0.92;
  parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.9 * bottom, 0.0}, {0.92 * bottom, 0.02 * height}, {bottom, 0.035 * height}, {bottom + 0.8 * (top - bottom), 0.8 * height}, {top - 0.012, height - 0.03}, {top, height - 0.024}, {top, height - 0.006}, {top - 0.006, height}, {top * 0.93, height - 0.003}, {top * 0.92, soil_z}, {0.0, soil_z}}, 36), 0, 0, 0, color)
                      .with(surface));
  parts.push_back(hidden(cyl(0, 0, top, 0.0, height, color)));
  parts.push_back(cyl(0, 0, top * 0.92, soil_z - 0.002, 0.004, {0.3, 0.21, 0.15}, false).with({"soil", 0.25, 0.0}));  // 흙
  if (shape == 0) {  // 항아리: 입구 쪽 얇은 테두리 띠 (이음매)
    parts.push_back(cyl(0, 0, top * 1.02, height * 0.8, 0.02, color, false).with(surface));
  }
  return parts;
}

// 다육 한 송이: 두꺼운 잎이 나선으로 겹친다 (키 · 반지름 s)
inline std::shared_ptr<const Mesh> rosette(double s) {
  fittings::Pile out;
  for (int k = 0; k < 16; ++k) out.add(fittings::leaf(s * (1.25 - 0.045 * k), s * 0.6, -0.25 * s, 2), 0, 0, -0.6 * s + 0.055 * s * k, 2.399963 * k, -(0.25 + 0.07 * k));
  return out.part({}).mesh;
}

// 식물 한 그루: 흙 윗면 (z = soil_z) 가운데에 자란다. size = 키 · 폭 배율 (m, 1 = 기본 크기), r = 화분 반지름 (잎이 퍼지는 폭을 잡는다).
//   kind 4 가지: 덩어리 (둥근 잎 뭉치) · 줄기 (가지 끝마다 잎 뭉치) · 다육 (작은 알맹이 여럿) · 넓은 덤불 (낮게 퍼진 잎)
inline std::vector<SolidPart> make_foliage(Variation& v, unsigned seed, double soil_z, double r, double size) {
  constexpr double kPi = 3.14159265358979323846;
  std::vector<SolidPart> parts;
  const int kind = v.pick(4);
  const Color green = v.shade({0.42, 0.75, 0.35}, 0.12);
  const Color leaf = v.shade({0.5, 0.8, 0.4}, 0.12);
  if (kind == 0) {  // 덩어리
    for (int i = 0, n = 3 + v.pick(4); i < n; ++i) {
      const double a = v.uniform(0.0, 2.0 * kPi), d = v.uniform(0.0, r * 1.1), s = v.uniform(0.14, 0.24) * size;
      const Color tone = v.shade(green, 0.1);
      const double z = soil_z + s * 0.8 + v.uniform(0.0, 0.35) * size;
      parts.push_back(mesh_part(fittings::tube(srf_simulator::bezier({0.0, 0.0, soil_z}, {0.0, 0.0, 0.5 * (soil_z + z)}, {0.6 * d * std::cos(a), 0.6 * d * std::sin(a), 0.4 * soil_z + 0.6 * z}, {d * std::cos(a), d * std::sin(a), z}, 8), 0.007 * std::max(0.6, size), 6), 0, 0, 0, {0.45, 0.36, 0.22}).with({"wood", 0.3, 0.1}));  // 가지
      parts.push_back(mesh_part(fittings::bush(seed * 13U + static_cast<unsigned>(i), s, 46, 0.55 * s, 0.24 * s), d * std::cos(a), d * std::sin(a), z, tone, a)
                          .with({"leaves", 0.3, 0.05}));
    }
  } else if (kind == 1) {  // 줄기: 흙에서 여러 갈래로 뻗고 끝마다 잎 뭉치
    for (int i = 0, n = 4 + v.pick(4); i < n; ++i) {
      const double a = v.uniform(0.0, 2.0 * kPi), spread = v.uniform(0.1, 0.5) * r, height = v.uniform(0.5, 0.9) * size;
      const double tx = spread * std::cos(a), ty = spread * std::sin(a);
      const std::vector<srf_simulator::Vec3f> path = srf_simulator::bezier({0.0, 0.0, soil_z}, {tx * 0.2, ty * 0.2, soil_z + height * 0.5}, {tx * 0.8, ty * 0.8, soil_z + height * 0.8},
                                                                          {tx, ty, soil_z + height}, 12);
      parts.push_back(mesh_part(srf_simulator::sweep(path, srf_simulator::circle_section(0.006 * std::max(0.6, size), 6), {0, 0, 1}), 0, 0, 0, {0.45, 0.36, 0.22})
                          .with({"wood", 0.3, 0.1}));
      for (const std::size_t k : {0U, 6U}) parts.push_back(hidden_rod(path[k], path[k + 6], 0.006 * std::max(0.6, size), {0.45, 0.36, 0.22}));  // 줄기 (충돌). 잎은 부딪히지 않는다
      parts.push_back(mesh_part(fittings::bush(seed * 23U + static_cast<unsigned>(i), v.uniform(0.09, 0.14) * size, 34, 0.1 * size, 0.045 * size), tx, ty,
                                soil_z + height + 0.04 * size, v.shade(leaf, 0.1), a)
                          .with({"leaves", 0.3, 0.05}));
    }
  } else if (kind == 2) {  // 다육: 작은 알맹이가 땅을 덮는다
    for (int i = 0, n = 10 + v.pick(9); i < n; ++i) {
      const double a = v.uniform(0.0, 2.0 * kPi), d = v.uniform(0.0, r * 1.05), s = v.uniform(0.03, 0.05) * std::max(0.8, size);
      parts.push_back(mesh_part(rosette(s), d * std::cos(a), d * std::sin(a), soil_z + s * 0.7,
                                v.shade({0.55, 0.7, 0.5}, 0.1), a)
                          .with({"leaves", 0.25, 0.1}));
    }
  } else {  // 넓은 덤불: 낮고 넓게 퍼진 잎 (세로로 눌린 뭉치)
    for (int i = 0, n = 5 + v.pick(4); i < n; ++i) {
      const double a = v.uniform(0.0, 2.0 * kPi), d = v.uniform(0.2, 0.9) * r, s = v.uniform(0.12, 0.18) * size;
      parts.push_back(mesh_part(fittings::bush(seed * 31U + static_cast<unsigned>(i), s, 42, 0.75 * s, 0.2 * s), d * std::cos(a), d * std::sin(a), soil_z + s * 0.6,
                                v.shade(green, 0.1), a)
                          .with({"leaves", 0.3, 0.05}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
