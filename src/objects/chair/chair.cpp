#include "srf_simulator/objects/chair/chair.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

Chair::Chair(double chair_radius, double seat_height, unsigned seed) : Solid(worn(make_parts(chair_radius, seat_height, seed), seed, Wear::furniture()), 5.0) {}

// seed 마다 고르는 구조: 다리 (네 다리 · 가운데 기둥 받침 · 네 다리 + 가로 고리) · 앉는 판 (사각 · 둥근) · 등받이 (판 · 가로살 셋) · 팔걸이
std::vector<SolidPart> Chair::make_parts(double chair_radius, double seat_height, unsigned seed) {
  Variation v(seed);
  const double s = chair_radius * 1.15;
  const Color oak = v.shade({0.85, 0.63, 0.42}, 0.04), iron{0.1, 0.1, 0.11};
  const int legs = v.pick(3);  // 0 = 네 다리 · 1 = 가운데 기둥 받침 · 2 = 네 다리 + 가로 고리
  const bool round_seat = v.chance(0.5), slatted = v.chance(0.5), arms = v.chance(0.4);
  std::vector<SolidPart> parts;
  if (round_seat) parts.push_back(cyl(0, 0, s, seat_height - 0.03, 0.03, oak).with({"wood", 0.5, 0.35}));
  else parts.push_back(box(0, 0, s, s, seat_height - 0.03, 0.03, oak).with({"wood", 0.5, 0.35}));
  if (legs == 1) {  // 가운데 기둥 + 둥근 받침
    parts.push_back(cyl(0, 0, 0.02, 0.0, seat_height - 0.03, iron).with({"plastic_1", 0.3, 0.5}));
    parts.push_back(cyl(0, 0, s * 0.8, 0.0, 0.02, iron).with({"plastic_1", 0.3, 0.5}));
  } else {
    for (const double sx : {-1.0, 1.0}) {
      for (const double sy : {-1.0, 1.0}) parts.push_back(cyl(sx * (s - 0.03), sy * (s - 0.03), 0.013, 0.0, seat_height - 0.03, iron).with({"plastic_1", 0.3, 0.5}));
    }
    if (legs == 2) {  // 가로 고리: 다리 사이를 잇는 얇은 판 (보이기만 한다)
      parts.push_back(box(0, 0, s - 0.03, s - 0.03, 0.12, 0.012, iron, false).with({"plastic_1", 0.3, 0.5}));
    }
  }
  // 등받이 기둥 (뒤쪽, 기둥 받침이면 한 개) + 등판
  const int back_posts = legs == 1 ? 1 : 2;
  for (int i = 0; i < back_posts; ++i) {
    const double y = back_posts == 1 ? 0.0 : (i == 0 ? -1.0 : 1.0) * (s - 0.03);
    parts.push_back(cyl(-s + 0.03, y, 0.012, seat_height, 0.4, iron).with({"plastic_1", 0.3, 0.5}));
  }
  if (slatted) {  // 가로살 셋
    for (int i = 0; i < 3; ++i) parts.push_back(box(-s + 0.03, 0, 0.012, s, seat_height + 0.2 + i * 0.07, 0.035, oak).with({"wood", 0.5, 0.35}));
  } else {
    parts.push_back(box(-s + 0.03, 0, 0.012, s, seat_height + 0.22, 0.16, oak).with({"wood", 0.5, 0.35}));
  }
  if (arms) {  // 팔걸이: 가운데 쪽 기둥 둘 + 판
    for (const double sy : {-1.0, 1.0}) {
      parts.push_back(cyl(-0.03, sy * (s - 0.03), 0.012, seat_height, 0.2, iron).with({"plastic_1", 0.3, 0.5}));
      parts.push_back(box(-0.03, sy * (s - 0.03), 0.12, 0.015, seat_height + 0.2, 0.03, oak).with({"wood", 0.5, 0.35}));
    }
  }
  return parts;
}

}  // namespace srf_simulator
