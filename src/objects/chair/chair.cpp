#include "srf_simulator/objects/chair/chair.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include "srf_simulator/mesh/mesh.hpp"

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
  std::vector<SolidPart> parts;
  // 앉는 판 (킨 4 는 천 쿠션)
  if (kind == 4) {
    parts.push_back(mesh_part(srf_simulator::rounded_box(s, s, 0.03, 0.02, 3), 0, 0, seat_z + 0.03, fabric_color).with({"fabric_3", 0.3, 0.0}));
  } else if (round_seat) {
    parts.push_back(cyl(0, 0, s, seat_z, 0.03, oak).with(wood));
  } else {
    parts.push_back(box(0, 0, s, s, seat_z, 0.03, oak).with(wood));
  }
  // 다리 · 받침 (모든 종류는 바닥에 닿는 충돌 몸을 가진다)
  if (kind == 0) {  // 네 다리
    for (const double sx : {-1.0, 1.0}) {
      for (const double sy : {-1.0, 1.0}) parts.push_back(cyl(sx * (s - 0.03), sy * (s - 0.03), 0.013, 0.0, seat_z, iron).with(tube_metal));
    }
  } else if (kind == 1) {  // 가운데 기둥 + 둥근 받침
    parts.push_back(cyl(0, 0, 0.02, 0.0, seat_z, iron).with(tube_metal));
    parts.push_back(cyl(0, 0, s * 0.8, 0.0, 0.02, iron).with(tube_metal));
  } else if (kind == 2) {  // 썰매: 바닥을 따라 앞뒤로 굽은 날 두 개 + 앞쪽 기둥
    for (const double sy : {-1.0, 1.0}) {
      const double y = sy * (s - 0.03);
      parts.push_back(mesh_part(srf_simulator::sweep({{-s + 0.02, y, 0.05}, {-s + 0.05, y, 0.012}, {s - 0.05, y, 0.012}, {s - 0.02, y, 0.05}},
                                                     srf_simulator::circle_section(0.012, 10), {0, 0, 1}, true),
                                0, 0, 0, iron)
                          .with(tube_metal));
      parts.push_back(hidden(box(0, y, s - 0.05, 0.02, 0.0, 0.024, iron)));  // 날의 바닥 몸 (보이지 않는 충돌)
      parts.push_back(cyl(s - 0.03, y, 0.012, 0.02, seat_z - 0.02, iron).with(tube_metal));
    }
  } else if (kind == 3) {  // 캔틸레버: 앞은 바닥에서 올라와 앉는 판 밑을 지나 뒤로 가고, 등받이 기둥이 된다
    for (const double sy : {-1.0, 1.0}) {
      const double y = sy * (s - 0.03);
      parts.push_back(mesh_part(srf_simulator::sweep({{s - 0.04, y, 0.03}, {s - 0.02, y, seat_z - 0.04}, {-s + 0.03, y, seat_z - 0.04}, {-s + 0.03, y, seat_z + 0.4}},
                                                     srf_simulator::circle_section(0.012, 10), {0, 1, 0}, false),
                                0, 0, 0, iron)
                          .with(tube_metal));
      parts.push_back(hidden(box(s - 0.04, y, 0.02, 0.02, 0.0, 0.03, iron)));  // 앞 발 (보이지 않는 충돌)
    }
  } else {  // 철제 프레임 + 천: 가는 쇠 다리 넷 (앉는 판 밑)
    for (const double sx : {-1.0, 1.0}) {
      for (const double sy : {-1.0, 1.0}) parts.push_back(cyl(sx * (s - 0.04), sy * (s - 0.04), 0.008, 0.0, seat_z, iron).with(tube_metal));
    }
  }
  // 등받이 (킨 3 은 기둥이 등받이 뼈대를 겸하므로 기둥 두 개를 따로 세우지 않는다)
  if (kind != 3) {
    const int back_posts = kind == 1 ? 1 : 2;
    for (int i = 0; i < back_posts; ++i) {
      const double y = back_posts == 1 ? 0.0 : (i == 0 ? -1.0 : 1.0) * (s - 0.03);
      parts.push_back(cyl(-s + 0.03, y, 0.012, seat_height, 0.4, iron).with(tube_metal));
    }
  }
  if (kind == 4) {  // 등받이 천
    parts.push_back(box(-s + 0.03, 0, 0.012, s, seat_height + 0.2, 0.2, fabric_color).with({"fabric_3", 0.3, 0.0}));
  } else if (slatted) {  // 가로살 셋
    for (int i = 0; i < 3; ++i) parts.push_back(box(-s + 0.03, 0, 0.012, s, seat_height + 0.2 + i * 0.07, 0.035, oak).with(wood));
  } else {
    parts.push_back(box(-s + 0.03, 0, 0.012, s, seat_height + 0.22, 0.16, oak).with(wood));
  }
  if (arms) {  // 팔걸이: 가운데 쪽 기둥 둘 + 판
    for (const double sy : {-1.0, 1.0}) {
      parts.push_back(cyl(-0.03, sy * (s - 0.03), 0.012, seat_height, 0.2, iron).with(tube_metal));
      parts.push_back(box(-0.03, sy * (s - 0.03), 0.12, 0.015, seat_height + 0.2, 0.03, oak).with(wood));
    }
  }
  return parts;
}

}  // namespace srf_simulator
