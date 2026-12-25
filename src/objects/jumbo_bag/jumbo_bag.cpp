#include "srf_simulator/objects/jumbo_bag/jumbo_bag.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

JumboBag::JumboBag(double side, double height, unsigned seed) : Solid(make_parts(side, height, seed), 60.0) {}

std::vector<SolidPart> JumboBag::make_parts(double side, double height, unsigned seed) {
  Variation v(seed);
  const double h = side / 2.0, belly = v.uniform(0.02, 0.05), lean_x = v.uniform(-0.025, 0.025), lean_y = v.uniform(-0.025, 0.025), phase = v.uniform(0.0, 6.28);
  const Color cloth = v.shade({0.86, 0.85, 0.8}, 0.07), web{0.1, 0.19, 0.4};
  const auto slump = [=](Vec3f p) {  // 바닥은 넓게 퍼지고 배가 부르고 주름이 진다. 아랫면은 평평하게 남는다
    const double t = std::clamp(p[2] / height + 0.5, 0.0, 1.0), swell = std::sin(kPi * std::min(1.0, 0.15 + 0.85 * t)), a = std::atan2(p[1], p[0]);
    const double k = 1.0 - belly / h + belly / h * 1.0 * swell + 0.008 * std::sin(9.0 * a + phase + 4.0 * t) * t - 0.06 * t * t;
    return Vec3f{p[0] * k + lean_x * t, p[1] * k + lean_y * t, p[2]};
  };
  std::vector<SolidPart> parts;
  Mesh sack = *warped(*pad(h, h, height / 2.0, 0.09, 0.085), slump);
  smooth_normals(sack, 0.9);
  parts.push_back(mesh_part(std::make_shared<const Mesh>(std::move(sack)), 0, 0, height / 2.0, cloth).with({"woven", 0.1, 0.12}).rough(0.75));
  const double top = height - 0.02;
  // 내용물: 눌린 병 · 상자 · 봉지 더미
  const Color stuff[] = {{0.62, 0.72, 0.78}, {0.55, 0.42, 0.28}, {0.8, 0.8, 0.77}, {0.2, 0.36, 0.55}, {0.35, 0.5, 0.36}, {0.6, 0.18, 0.14}};
  for (int kind = 0; kind < 6; ++kind) {
    Pile heap;
    for (int i = 0; i < 7; ++i) {
      const double r = 0.8 * h * std::sqrt(v.uniform(0.0, 1.0)), a = v.uniform(0.0, 2.0 * kPi), x = r * std::cos(a) + lean_x, y = r * std::sin(a) + lean_y, z = top + 0.17 * (1.0 - r * r / (h * h)) - v.uniform(0.02, 0.07);
      const double yaw = v.uniform(0.0, 6.28), pitch = v.uniform(-0.6, 0.6), roll = v.uniform(-0.6, 0.6);
      if (kind == 0 || kind == 4) heap.add(lathe({{0.0, -0.1}, {0.032, -0.095}, {0.03, 0.04}, {0.013, 0.085}, {0.013, 0.105}, {0.0, 0.105}}, 10), x, y, z, yaw, 1.4 + pitch, roll);
      else if (kind == 1) heap.add(rounded_box(v.uniform(0.07, 0.13), v.uniform(0.05, 0.1), v.uniform(0.02, 0.05), 0.004, 1), x, y, z, yaw, pitch, roll);
      else heap.add(crumple(*lumpy_sphere(v.uniform(0.06, 0.1), 0.35, seed * 31U + static_cast<unsigned>(kind * 7 + i), 6), 0.01, seed + static_cast<unsigned>(i), 20.0), x, y, z, yaw);
    }
    const bool shiny = kind != 1;
    parts.push_back(heap.part(v.shade(stuff[kind], 0.12), {"plastic_1", 0.2, shiny ? 0.6 : 0.05}));
  }
  Pile straps;  // 옆면을 타고 올라온 멜빵 고리 넷
  const double e = 0.86 * h;
  for (const double sx : {-1.0, 1.0}) for (const double sy : {-1.0, 1.0}) {
    const double x = sx * e, y = sy * e, tilt = v.uniform(-0.05, 0.05);
    straps.add(sweep(bezier({x + lean_x, y - sy * 0.13, height - 0.12}, {x + tilt, y - sy * 0.11, height + 0.22}, {x + tilt, y - sy * 0.02, height + 0.2}, {x + lean_x - sx * 0.06, y + lean_y, height - 0.12}, 8), rounded_rect_section(0.024, 0.003, 0.001, 1), {0.4 * sx, 1.0, 0.0}));
  }
  parts.push_back(straps.part(web, {"fabric_3", 0.1}));
  for (const double face : {0.0, kPi}) {
    SolidPart print = mesh_part(warped(*image_grid(0.56, 0.35, 8, 4), [=](Vec3f p) {
      const double z = p[2] + 0.04, t = z / height + 0.5, a = std::atan2(p[1], h), swell = std::sin(kPi * std::min(1.0, 0.15 + 0.85 * t));
      const double k = 1.0 - belly / h + belly / h * swell + 0.008 * std::sin(9.0 * (a + face) + phase + 4.0 * t) * t - 0.06 * t * t, sign = face == 0.0 ? 1.0 : -1.0;
      return Vec3f{h * k + sign * lean_x * t + 0.004, p[1] * k + sign * lean_y * t, z};
    }), 0, 0, height / 2.0, {0.95, 0.95, 0.95}, face).with({"bag_print", 1.0, 0.1});
    parts.push_back(print.rough(0.7));
  }
  parts.push_back(hidden(box(lean_x / 2.0, lean_y / 2.0, h * 0.97, h * 0.97, 0.0, height - 0.02, cloth)));
  parts.push_back(hidden(cyl(lean_x, lean_y, 0.6 * h, height - 0.02, 0.13, cloth)));
  return parts;
}
}  // namespace srf_simulator
