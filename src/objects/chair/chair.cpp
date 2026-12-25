#include "srf_simulator/objects/chair/chair.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/mesh/mesh.hpp"

#include <cmath>

namespace srf_simulator {

Chair::Chair(double chair_radius, double seat_height, unsigned seed) : Solid(worn(make_parts(chair_radius, seat_height, seed), seed, Wear::furniture()), 5.0) {}

// seed 마다 고르는 구조 (실루엣 종류는 seed % 5 로 돌아가 8 seed 가 다섯 가지를 모두 쓴다):
//   0 네 다리 · 1 가운데 기둥 받침 · 2 썰매 (곡선 날 두 개) · 3 캔틸레버 (구부러진 관 한 벌) · 4 철제 프레임 + 천 자리
//   등받이는 판 또는 가로살 (seed / 5 로 고른다), 앉는 판은 사각 · 둥근 중 seed 로, 팔걸이는 seed 로
std::vector<SolidPart> Chair::make_parts(double chair_radius, double seat_height, unsigned seed) {
  Variation v(seed);
  const double s = chair_radius * 1.15;
  const int kind = static_cast<int>(seed % 5), slatted = static_cast<int>((seed / 5) % 2);
  const Color oak = v.shade({0.85, 0.63, 0.42}, 0.04), iron{0.1, 0.1, 0.11}, fabric_color = v.shade({0.3, 0.3, 0.33}, 0.05);
  const bool round_seat = kind != 4 && v.chance(0.5), arms = kind != 2 && v.chance(0.4);
  const Surface wood{"wood", 0.5, 0.35}, tube_metal{"plastic_1", 0.3, 0.5};
  const double seat_z = seat_height - 0.03;
  using namespace fittings;
  std::vector<SolidPart> parts;
  Pile frame, rubber, screws;  // 관 · 발 · 나사
  const auto post = [&](double x, double y, double r, double z0, double h) {  // 곧은 관: 부딪히는 것은 원기둥 그대로
    parts.push_back(hidden(cyl(x, y, r, z0, h, iron)));
    frame.add(tube({{x, y, z0}, {x, y, z0 + h}}, r, 14));
  };
  const auto glide = [&](double x, double y, double r) { rubber.add(lathe({{0.0, 0.0}, {r, 0.0}, {r, 0.016}, {0.8 * r, 0.022}, {0.0, 0.022}}, 14), x, y, 0.0); };
  // 앉는 판: 엉덩이 자리가 5 mm 파였다 (킨 4 는 천 쿠션)
  const auto dished = [s](double deep) {
    return [s, deep](Vec3f p) { const double d = std::hypot((p[0] + 0.02) / (0.85 * s), p[1] / (0.85 * s)); return Vec3f{p[0], p[1], p[2] - (p[2] > 0.0 && d < 1.0 ? deep * (1.0 - d * d) * (1.0 - d * d) : 0.0)}; };
  };
  if (kind == 4) {
    parts.push_back(mesh_part(pad(s, s, 0.03, 0.022, 0.03, dished(-0.012)), 0, 0, seat_z + 0.03, fabric_color).with({"fabric_3", 0.3, 0.0}));
    Pile welt;
    for (const double z : {-0.012, 0.014}) welt.add(sweep({{s - 0.002, -s + 0.022, z}, {s - 0.002, s - 0.022, z}}, circle_section(0.0022, 6), {0, 0, 1}), 0, 0, seat_z + 0.03).add(sweep({{-s + 0.002, -s + 0.022, z}, {-s + 0.002, s - 0.022, z}}, circle_section(0.0022, 6), {0, 0, 1}), 0, 0, seat_z + 0.03);
    parts.push_back(welt.part({0.16, 0.16, 0.18}, {"fabric_3", 0.3, 0.0}));
  } else if (round_seat) {
    parts.push_back(mesh_part(lathe({{0.0, -0.015}, {s - 0.008, -0.015}, {s, -0.007}, {s, 0.007}, {s - 0.006, 0.015}, {0.72 * s, 0.014}, {0.4 * s, 0.010}, {0.0, 0.009}}, 40), 0, 0, seat_z + 0.015, oak).with(wood));
    parts.push_back(hidden(cyl(0, 0, s, seat_z, 0.03, oak)));
  } else {
    parts.push_back(mesh_part(pad(s, s, 0.015, 0.009, 0.024, dished(0.005)), 0, 0, seat_z + 0.015, oak).with(wood));
    parts.push_back(hidden(box(0, 0, s, s, seat_z, 0.03, oak)));
  }
  // 다리 · 받침 (모든 종류는 바닥에 닿는 충돌 몸을 가진다)
  if (kind == 0 || kind == 4) {  // 네 다리 (4 는 가는 쇠 다리) + 가로대
    const double in = kind == 0 ? s - 0.03 : s - 0.04, r = kind == 0 ? 0.013 : 0.008;
    for (const double sx : {-1.0, 1.0}) {
      for (const double sy : {-1.0, 1.0}) post(sx * in, sy * in, r, 0.0, seat_z), glide(sx * in, sy * in, r + 0.004);
      frame.add(tube({{sx * in, -in, seat_z - 0.02}, {sx * in, in, seat_z - 0.02}}, 0.7 * r)).add(tube({{-in, sx * in, seat_z - 0.02}, {in, sx * in, seat_z - 0.02}}, 0.7 * r));
      frame.add(tube({{-in, sx * in, 0.16}, {in, sx * in, 0.16}}, 0.55 * r));
    }
    frame.add(tube({{0.0, -in, 0.16}, {0.0, in, 0.16}}, 0.55 * r));
  } else if (kind == 1) {  // 가운데 기둥 + 둥근 받침
    parts.push_back(hidden(cyl(0, 0, 0.02, 0.0, seat_z, iron))), parts.push_back(hidden(cyl(0, 0, s * 0.8, 0.0, 0.02, iron)));
    frame.add(lathe({{0.0, 0.002}, {s * 0.79, 0.002}, {s * 0.8, 0.008}, {s * 0.76, 0.015}, {0.05, 0.022}, {0.032, 0.04}, {0.022, 0.07}, {0.02, 0.09}, {0.02, seat_z - 0.03}, {0.045, seat_z - 0.006}, {0.045, seat_z}}, 32));
  } else if (kind == 2) {  // 썰매: 바닥을 따라 앞뒤로 굽은 날 두 개 + 앞쪽 기둥
    for (const double sy : {-1.0, 1.0}) {
      const double y = sy * (s - 0.03);
      frame.add(tube({{-s + 0.02, y, 0.05}, {-s + 0.03, y, 0.024}, {-s + 0.05, y, 0.012}, {s - 0.05, y, 0.012}, {s - 0.034, y, 0.02}, {s - 0.03, y, 0.04}}, 0.012));
      frame.add(tube({{-s + 0.02, y, 0.05}, {-s + 0.03, y, seat_z}}, 0.012));
      parts.push_back(hidden(box(0, y, s - 0.05, 0.02, 0.0, 0.024, iron)));  // 날의 바닥 몸 (보이지 않는 충돌)
      post(s - 0.03, y, 0.012, 0.02, seat_z - 0.02);
      for (const double x : {-0.6, 0.6}) rubber.add(rounded_box(0.02, 0.014, 0.006, 0.003, 1), x * s, y, 0.006);
    }
    frame.add(tube({{0.0, -s + 0.03, 0.012}, {0.0, s - 0.03, 0.012}}, 0.009));
  } else {  // 캔틸레버: 앞은 바닥에서 올라와 앉는 판 밑을 지나 뒤로 가고, 등받이 기둥이 된다
    for (const double sy : {-1.0, 1.0}) {
      const double y = sy * (s - 0.03);
      frame.add(tube({{-s + 0.04, y, 0.012}, {s - 0.07, y, 0.012}, {s - 0.045, y, 0.018}, {s - 0.032, y, 0.045}, {s - 0.024, y, seat_z - 0.075}, {s - 0.03, y, seat_z - 0.045}, {s - 0.055, y, seat_z - 0.025},
                      {-s + 0.06, y, seat_z - 0.025}, {-s + 0.036, y, seat_z - 0.01}, {-s + 0.03, y, seat_z + 0.03}, {-s + 0.03, y, seat_z + 0.4}}, 0.012));
      parts.push_back(hidden(box(s - 0.04, y, 0.02, 0.02, 0.0, 0.03, iron)));  // 앞 발 (보이지 않는 충돌)
    }
    frame.add(tube({{-s + 0.04, -s + 0.03, 0.012}, {-s + 0.04, s - 0.03, 0.012}}, 0.012));
  }
  // 등받이 (킨 3 은 기둥이 등받이 뼈대를 겸하므로 기둥 두 개를 따로 세우지 않는다)
  if (kind != 3) {
    const int back_posts = kind == 1 ? 1 : 2;
    for (int i = 0; i < back_posts; ++i) {
      const double y = back_posts == 1 ? 0.0 : (i == 0 ? -1.0 : 1.0) * (s - 0.03);
      post(-s + 0.03, y, 0.012, seat_height, 0.4);
      frame.add(lathe({{0.012, 0.0}, {0.009, 0.006}, {0.0, 0.008}}, 12), -s + 0.03, y, seat_height + 0.4);
    }
  }
  const auto rest = [&](double z0, double h, Color color, const Surface& surface, double thick) {  // 가운데가 뒤로 1 cm 휜 등판
    parts.push_back(mesh_part(pad(thick, s, h / 2.0, thick, 0.03, [s](Vec3f p) { return Vec3f{p[0] - 0.010 * (1.0 - p[1] * p[1] / (s * s)) + 0.022, p[1], p[2]}; }), -s + 0.03, 0, z0 + h / 2.0, color).with(surface));
    parts.push_back(hidden(box(-s + 0.03, 0, 0.012, s, z0, h, color)));
    for (const double sy : {-1.0, 1.0}) if (kind != 1) screws.add(bolt(0.005), -s + 0.05 + thick, sy * (s - 0.03), z0 + h / 2.0, 0.0, 1.5707963267948966);
  };
  if (kind == 4) {  // 등받이 천
    rest(seat_height + 0.2, 0.2, fabric_color, {"fabric_3", 0.3, 0.0}, 0.018);
  } else if (slatted) {  // 가로살 셋
    for (int i = 0; i < 3; ++i) rest(seat_height + 0.2 + i * 0.07, 0.035, oak, wood, 0.008);
  } else {
    rest(seat_height + 0.22, 0.16, oak, wood, 0.008);
  }
  if (arms) {  // 팔걸이: 가운데 쪽 기둥 둘 + 판
    for (const double sy : {-1.0, 1.0}) {
      post(-0.03, sy * (s - 0.03), 0.012, seat_height, 0.2);
      parts.push_back(mesh_part(pad(0.12, 0.015, 0.015, 0.012, 0.03), -0.03, sy * (s - 0.03), seat_height + 0.215, oak).with(wood));
      parts.push_back(hidden(box(-0.03, sy * (s - 0.03), 0.12, 0.015, seat_height + 0.2, 0.03, oak)));
    }
  }
  parts.push_back(frame.part(iron, tube_metal));
  if (kind == 0 || kind == 4 || kind == 2) parts.push_back(rubber.part({0.06, 0.06, 0.06}, {"rubber", 0.1, 0.1}));
  if (kind != 1) parts.push_back(screws.part({0.7, 0.71, 0.73}, {"brushed_metal", 0.1, 0.7}).metal());
  return parts;
}

}  // namespace srf_simulator
