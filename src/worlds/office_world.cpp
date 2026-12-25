#include "srf_simulator/worlds/office_world.hpp"

#include <cmath>
#include <memory>
#include <optional>
#include <vector>

#include "srf_simulator/objects/barrel/barrel.hpp"
#include "srf_simulator/objects/bench/bench.hpp"
#include "srf_simulator/objects/bookshelf/bookshelf.hpp"
#include "srf_simulator/objects/cabinet/cabinet.hpp"
#include "srf_simulator/objects/chair/chair.hpp"
#include "srf_simulator/objects/crate/crate.hpp"
#include "srf_simulator/objects/desk/desk.hpp"
#include "srf_simulator/objects/door/door.hpp"
#include "srf_simulator/objects/partition/partition.hpp"
#include "srf_simulator/objects/pillar/pillar.hpp"
#include "srf_simulator/objects/planter/planter.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/table/table.hpp"
#include "srf_simulator/objects/wall_segment/wall_segment.hpp"

namespace srf_simulator::worlds {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kThick = 0.1, kHeight = 2.6;
constexpr double kDoor = 1.2 - kThick;      // 벽을 비운 폭
constexpr double kFrame = 0.06;             // 문틀 (Door 의 양옆 기둥 폭)
constexpr double kDoorHeight = 2.1;
constexpr double kJoin = 0.02;              // 벽 끝이 만나는 벽의 가운데 선을 넘는 길이: 어긋나고 굴곡져도 틈이 없고, 반대쪽 면으로 뚫고 나오지도 않는다
constexpr double kOpenLimit = 1.6;          // 문짝이 가장 크게 열린 각 (rad)
constexpr double kClear = 1.4;              // 사람이 지나는 문: 이만큼은 열려 있다
const Color kWallColor{0.85, 0.84, 0.8};

struct Leaf {
  Door::Style hinge;       // SwingLeft · SwingRight
  bool flip;               // false = 가로 벽은 북쪽 · 세로 벽은 서쪽으로 열린다, true = 반대쪽
  double least_open;       // 쉬는 각의 아래 한계 (rad)
};
struct Doorway {
  double at;                         // 벽을 따라 문 가운데 자리
  std::optional<Leaf> leaf = {};     // 문이 달릴 수 있는 자리 (여는 쪽은 가구 · 걷는 길을 피해 골랐다). 없으면 늘 빈 자리
};
}  // namespace

OfficeWorld::OfficeWorld(unsigned seed, double wall_waviness) {
  enable_physics();
  Variation v(seed);
  unsigned next = seed * 1000U;
  const auto put = [&](auto object, double x, double y, double yaw = 0.0) { add(std::move(object), srf_engine::msgs::Pose2D{x, y, yaw}); };
  // 벽 한 줄: 문 자리들을 비우고 나머지를 조각으로 놓는다. 가로 = yaw 0, 세로 = yaw 90°
  const auto wall = [&](bool horizontal, double fixed, double from, double to, const std::vector<Doorway>& doors) {
    // 줄 전체가 아주 조금 비뚤다: 양 끝이 제자리에서 벗어난 차 ≤ DIN 18202 표 2 의 직각도 한계 (6 ~ 15 m 에 16 mm, 15 ~ 30 m 에 20 mm — 출처는 wall_waviness.hpp)
    const double tolerance = to - from > 15.0 ? 0.020 : 0.016;
    const double begin = v.uniform(-tolerance / 2.0, tolerance / 2.0), end = v.uniform(-tolerance / 2.0, tolerance / 2.0);
    const double turn = std::atan2(end - begin, to - from), yaw = horizontal ? turn : kPi / 2.0 - turn;
    const auto place = [&](auto object, double along, double extra_yaw = 0.0) {
      const double across = fixed + begin + (end - begin) * (along - from) / (to - from);
      put(std::move(object), horizontal ? along : across, horizontal ? across : along, yaw + extra_yaw);
    };
    const auto piece = [&](double a, double b) { place(std::make_unique<WallSegment>(b - a, kThick, kHeight, kWallColor, next++, wall_waviness), (a + b) / 2.0); };
    double at = from - kJoin;
    for (const Doorway& door : doors) {
      piece(at, door.at - kDoor / 2.0);
      at = door.at + kDoor / 2.0;
      if (!door.leaf || !v.chance(0.7)) continue;
      place(std::make_unique<Door>(kDoor - 2.0 * kFrame, kDoorHeight, kThick, next++, door.leaf->hinge, v.uniform(door.leaf->least_open, kOpenLimit)), door.at,
            door.leaf->flip ? kPi : 0.0);
      const double top = kDoorHeight + 0.05;  // 문틀 위 벽
      place(std::make_unique<Solid>(std::vector<SolidPart>{box(0, 0, kDoor / 2.0, kThick / 2.0, top, kHeight - top, kWallColor).with({"plaster_1", 2.0, 0.08})}, 0.0), door.at);
    }
    piece(at, to + kJoin);
  };
  const auto hwall = [&](double y, double xa, double xb, const std::vector<Doorway>& doors = {}) { wall(true, y, xa, xb, doors); };
  const auto vwall = [&](double x, double ya, double yb, const std::vector<Doorway>& doors = {}) { wall(false, x, ya, yb, doors); };
  constexpr auto kLeft = Door::Style::SwingLeft, kRight = Door::Style::SwingRight;

  hwall(-1.0, -1.0, 29.0);  // 바깥 벽
  hwall(17.0, -1.0, 29.0);
  vwall(-1.0, -1.0, 17.0);
  vwall(29.0, -1.0, 17.0);
  hwall(7.0, -1.0, 29.0, {{3.0, Leaf{kLeft, true, kClear}}, {10.0, Leaf{kLeft, false, kClear}}, {17.0, Leaf{kRight, true, kClear}}, {24.0}});  // 복도 남쪽 벽
  hwall(9.0, -1.0, 29.0, {{3.0, Leaf{kLeft, false, kClear}}, {9.5, Leaf{kLeft, false, 0.0}}, {17.0, Leaf{kRight, false, 0.0}}, {25.0}});       // 복도 북쪽 벽
  vwall(11.0, -1.0, 7.0, {{3.0, Leaf{kLeft, true, 0.0}}});       // 열린 사무 공간 | 회의실 1
  vwall(19.0, -1.0, 7.0, {{3.0, Leaf{kLeft, true, 0.0}}});       // 회의실 1 | 회의실 2
  vwall(6.0, 9.0, 17.0, {{11.0, Leaf{kLeft, false, kClear}}});   // 북쪽 방 사이
  vwall(13.0, 9.0, 17.0, {{11.0, Leaf{kLeft, false, kClear}}});
  vwall(21.0, 9.0, 17.0, {{11.0, Leaf{kLeft, false, kClear}}});

  // 열린 사무 공간: 책상 줄 · 칸막이 · 서랍장 · 책장 · 기둥 · 화분 · 의자 · 상자
  for (const double y : {1.8, 4.6}) {
    for (const double x : {2.5, 6.0}) {
      put(std::make_unique<Desk>(2.0, 0.8), x, y);
      put(std::make_unique<Partition>(1.0), x, y + 0.94, kPi / 2.0);  // 책상 뒷전 (y + 0.4) 에서 시작한다: 0.7 이던 때는 책상을 파고들어 1 m 밀어냈다
      put(std::make_unique<Chair>(), x, y - 0.8);
    }
  }
  put(std::make_unique<Cabinet>(0.6, 1.0, 1.0), 9.8, 3.0);
  put(std::make_unique<Bookshelf>(0.4, 0.8, 1.8), 0.2, 6.5);
  put(std::make_unique<Pillar>(), 8.0, 3.2);
  put(std::make_unique<Pillar>(), 4.2, 3.4);
  put(std::make_unique<Planter>(), 10.2, 6.2);
  put(std::make_unique<Crate>(), 5.0, 6.2);
  // 회의실 둘: 큰 탁자 · 의자 · 책장
  put(std::make_unique<Table>(2.8, 1.2), 15.0, 3.0);
  put(std::make_unique<Chair>(), 12.0, 5.8);
  put(std::make_unique<Table>(3.2, 1.4), 24.0, 2.4);
  put(std::make_unique<Bookshelf>(0.5, 2.8, 1.6), 27.7, 4.5);
  // 북쪽 방 넷: 책상 · 책장
  for (const double x : {2.5, 9.5, 17.0, 25.0}) {
    put(std::make_unique<Desk>(2.0, 0.9), x, 14.6);
    put(std::make_unique<Bookshelf>(1.2, 0.6, 1.9), x - 1.6, 16.5);
  }
  put(std::make_unique<Crate>(0.6, 0.45), 2.0, 12.3);
  put(std::make_unique<Barrel>(), 27.0, 10.3);
  put(std::make_unique<Planter>(), 15.5, 10.2);
  // 복도 안: 기둥 · 벤치
  put(std::make_unique<Pillar>(0.18, 2.6), 14.0, 7.3);
  put(std::make_unique<Bench>(1.6, 0.24), 21.0, 8.8);
}

}  // namespace srf_simulator::worlds
