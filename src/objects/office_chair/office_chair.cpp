#include "srf_simulator/objects/office_chair/office_chair.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


OfficeChair::OfficeChair(double seat_height, unsigned seed) : Solid(worn(make_parts(seat_height, seed), seed, Wear::furniture()), 9.0) {}

std::vector<SolidPart> OfficeChair::make_parts(double seat_height, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  const double sh = v.jitter(seat_height, 0.05), recline = v.uniform(-0.03, 0.04), spin = v.uniform(0.0, 2.0 * kPi / 5.0);
  const Color fabric = v.shade({0.34, 0.34, 0.36}, 0.08), accent = v.shade({1.0, 0.5, 0.12}, 0.06), black{0.13, 0.13, 0.14}, chrome{0.78, 0.79, 0.81};
  // 천: 의자 천갈이 짜임 (그림 한 장 30 cm → 짜임 한 칸 ≈ 3 mm, 2 m 밖에서도 결이 보인다) · 등받이 아래 = 그물 메시
  // 구조 (seed): 받침 = 다섯 발 · 네 발 · back = 0 메시 + 주황 윗판 · 1 천 등받이 (메시 · 주황 없음) · 2 낮은 등받이 (윗판 없음)
  const int nlegs = v.chance(0.5) ? 5 : 4, back_style = v.pick(3);
  const Surface upholstery{v.chance(0.1) ? "fabric_2" : "fabric_3", 0.3, 0.0}, net{"mesh_fabric", 0.08, 0.05};
  const Surface mesh_cloth = upholstery, plastic{v.material("plastic", {2, 3}), 0.2, 0.45},
      metal{v.material("metal", {3, 4}), 0.15, 0.85};
  std::vector<SolidPart> parts;
  // 받침: 가운데 통 + 휘어 내려가는 다리 (다섯 또는 네 개, 둥근 직사각형 단면) + 다리 끝 바퀴
  parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.085}, {0.05, 0.085}, {0.056, 0.098}, {0.034, 0.118}, {0.0, 0.118}}), 0, 0, 0, black).with(plastic));
  Mesh legs;
  for (int k = 0; k < nlegs; ++k) {
    const double a = spin + 2.0 * kPi * k / nlegs, c = std::cos(a), s = std::sin(a);
    legs.append(*srf_simulator::sweep(srf_simulator::bezier({0.04 * c, 0.04 * s, 0.1}, {0.15 * c, 0.15 * s, 0.1}, {0.25 * c, 0.25 * s, 0.085}, {0.3 * c, 0.3 * s, 0.062}, 12),
                                      srf_simulator::rounded_rect_section(0.017, 0.012, 0.007, 3)));
    parts.push_back(mesh_part(srf_simulator::rounded_box(0.018, 0.012, 0.016, 0.006), 0.3 * c, 0.3 * s, 0.048, black, a).with(plastic));
    parts.push_back(sphere(0.3 * c, 0.3 * s, 0.026, 0.026, black, false).with({"rubber", 0.05, 0.2}));
  }
  parts.push_back(mesh_part(std::make_shared<Mesh>(legs), 0, 0, 0, black).with(plastic));
  // 가스 실린더 (아래 검은 주름 덮개 + 위 크롬 기둥)
  parts.push_back(mesh_part(srf_simulator::lathe({{0.033, 0.115}, {0.036, 0.14}, {0.033, 0.165}, {0.036, 0.19}, {0.033, 0.215}, {0.03, 0.23}}), 0, 0, 0, black).with(plastic));
  parts.push_back(mesh_part(srf_simulator::lathe({{0.024, 0.22}, {0.024, sh - 0.1}, {0.02, sh - 0.09}}), 0, 0, 0, chrome).with(metal));
  // 앉는 판 아래 기구 · 쿠션
  parts.push_back(mesh_part(srf_simulator::rounded_box(0.1, 0.09, 0.022, 0.01), -0.01, 0, sh - 0.09, black).with(plastic));
  // 쿠션: 앉은 자국처럼 살짝 주름진 둥근 방석 + 윗면 가장자리를 두르는 파이핑 (천을 꿰맨 솔기)
  parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(0.245, 0.24, 0.042, 0.04, 5), 0.003, seed + 5U), 0.02, 0, sh - 0.042, fabric).with(mesh_cloth));
  {
    std::vector<srf_simulator::Vec3f> rim;
    for (int k = 0; k <= 48; ++k) {  // 방석 윗면 둘레 (초타원: 모서리가 둥근 사각)
      const double a = 2.0 * kPi * k / 48.0, cx = std::cos(a), cy = std::sin(a);
      const double ex = 0.205 + 0.04 * std::fabs(cx), ey = 0.2 + 0.04 * std::fabs(cy);
      rim.push_back({0.02 + std::copysign(std::pow(std::fabs(cx), 0.25), cx) * ex, std::copysign(std::pow(std::fabs(cy), 0.25), cy) * ey, sh - 0.012});
    }
    parts.push_back(mesh_part(srf_simulator::sweep(rim, srf_simulator::circle_section(0.005, 8), {0, 0, 1}, false), 0, 0, 0, {fabric[0] * 0.7, fabric[1] * 0.7, fabric[2] * 0.7})
                        .with(mesh_cloth));
  }
  // 등받이 지지대 (의자 뒤로 휘어 올라가는 관)
  parts.push_back(mesh_part(srf_simulator::sweep(srf_simulator::bezier({-0.06, 0, sh - 0.085}, {-0.2, 0, sh - 0.09}, {-0.27, 0, sh - 0.05}, {-0.27 - recline * 0.4, 0, sh + 0.16}, 16),
                                                 srf_simulator::rounded_rect_section(0.03, 0.012, 0.008, 3), {1, 0, 0}),
                            0, 0, 0, black)
                      .with(plastic));
  // 등받이: 요추 곡선을 따라 둥근 판을 민다. 구조에 따라 아래 검정 메시 · 위 주황 (0) · 천 한 장 (1) · 낮은 메시 (2)
  const auto back_section = srf_simulator::rounded_rect_section(0.22, 0.022, 0.02, 4);
  const double back_top = back_style == 2 ? 0.33 : 0.57;
  parts.push_back(mesh_part(srf_simulator::sweep(srf_simulator::bezier({-0.245, 0, sh + 0.05}, {-0.235, 0, sh + 0.14}, {-0.25 - recline * 0.5, 0, sh + 0.24}, {-0.265 - recline, 0, sh + 0.33}, 14),
                                                 back_section, {1, 0, 0}),
                            0, 0, 0, fabric)
                      .with(back_style == 1 ? mesh_cloth : net));
  if (back_style == 0) {
    parts.push_back(mesh_part(srf_simulator::sweep(srf_simulator::bezier({-0.265 - recline, 0, sh + 0.335}, {-0.28 - recline * 1.3, 0, sh + 0.42}, {-0.29 - recline * 1.6, 0, sh + 0.5}, {-0.29 - recline * 1.8, 0, sh + 0.57}, 12),
                                                   back_section, {1, 0, 0}),
                              0, 0, 0, accent)
                        .with(mesh_cloth));
  } else if (back_style == 1) {
    parts.push_back(mesh_part(srf_simulator::sweep(srf_simulator::bezier({-0.265 - recline, 0, sh + 0.335}, {-0.28 - recline * 1.3, 0, sh + 0.42}, {-0.29 - recline * 1.6, 0, sh + 0.5}, {-0.29 - recline * 1.8, 0, sh + 0.57}, 12),
                                                   back_section, {1, 0, 0}),
                              0, 0, 0, fabric)
                        .with(mesh_cloth));
  }
  // 팔걸이 (대부분 있다): 옆 기둥 + 패드
  if (v.chance(0.8)) {
    for (const double side : {-1.0, 1.0}) {
      parts.push_back(mesh_part(srf_simulator::sweep(srf_simulator::bezier({-0.02, side * 0.2, sh - 0.07}, {-0.02, side * 0.27, sh - 0.06}, {-0.02, side * 0.27, sh + 0.05}, {-0.02, side * 0.265, sh + 0.17}, 12),
                                                     srf_simulator::rounded_rect_section(0.022, 0.011, 0.008, 3), {1, 0, 0}),
                                0, 0, 0, black)
                          .with(plastic));
      parts.push_back(mesh_part(srf_simulator::rounded_box(0.12, 0.035, 0.014, 0.012), 0.02, side * 0.265, sh + 0.18, {0.2, 0.2, 0.21}).with({v.material("leather", {1, 2, 3}), 0.1, 0.3}));
    }
  }
  // 충돌: 받침 원판 · 앉는 판 · 등받이 (보이지 않는 단순한 모양)
  parts.push_back(hidden(cyl(0, 0, 0.31, 0.0, 0.11, black)));
  parts.push_back(hidden(box(0.02, 0, 0.245, 0.24, sh - 0.11, 0.11, fabric)));
  parts.push_back(hidden(box(-0.27, 0, 0.03, 0.22, sh, back_top, fabric)));
  return parts;
}

}  // namespace srf_simulator
