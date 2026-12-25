#include "srf_simulator/worlds/classroom_world.hpp"

#include <memory>
#include <vector>

#include "srf_simulator/objects/acoustic_ceiling/acoustic_ceiling.hpp"
#include "srf_simulator/objects/bookshelf/bookshelf.hpp"
#include "srf_simulator/objects/cabinet/cabinet.hpp"
#include "srf_simulator/objects/cardboard_box/cardboard_box.hpp"
#include "srf_simulator/objects/ceiling_diffuser/ceiling_diffuser.hpp"
#include "srf_simulator/objects/ceiling_grid/ceiling_grid.hpp"
#include "srf_simulator/objects/ceiling_light/ceiling_light.hpp"
#include "srf_simulator/objects/desk/desk.hpp"
#include "srf_simulator/objects/door/door.hpp"
#include "srf_simulator/objects/floor_outlet/floor_outlet.hpp"
#include "srf_simulator/objects/laptop/laptop.hpp"
#include "srf_simulator/objects/monitor/monitor.hpp"
#include "srf_simulator/objects/office_chair/office_chair.hpp"
#include "srf_simulator/objects/parquet_floor/parquet_floor.hpp"
#include "srf_simulator/objects/poster_partition/poster_partition.hpp"
#include "srf_simulator/objects/potted_plant/potted_plant.hpp"
#include "srf_simulator/objects/smoke_detector/smoke_detector.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/sprinkler/sprinkler.hpp"
#include "srf_simulator/objects/wall_segment/wall_segment.hpp"
#include "srf_simulator/objects/white_column/white_column.hpp"
#include "srf_simulator/objects/window_wall/window_wall.hpp"

namespace srf_simulator::worlds {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kWidth = 11.0, kDepth = 17.2, kCeiling = 2.9, kThick = 0.12;
constexpr double kCorridor = 2.4;                     // 문 밖 복도의 폭
constexpr double kDoorWidth = 0.95, kDoorHeight = 2.1, kFrame = 0.06;
const Color kWall{0.93, 0.93, 0.91};
}  // namespace

ClassroomWorld::ClassroomWorld(unsigned seed, double wall_waviness) {
  enable_physics();
  Variation v(seed);
  unsigned next = seed * 1000U;
  // mess: 흐트러짐 (1 ≈ ±6 cm · ±3°) — coworking_world.cpp 와 같다
  const auto put = [&](auto object, double x, double y, double yaw = 0.0, double mess = 0.0) {
    add(std::move(object), srf_engine::msgs::Pose2D{x + v.uniform(-0.06, 0.06) * mess, y + v.uniform(-0.06, 0.06) * mess, yaw + v.uniform(-0.05, 0.05) * mess});
  };
  const auto wall = [&](double from, double to, double y, double height = kCeiling) {  // x 를 따라
    put(std::make_unique<WallSegment>(to - from, kThick, height, kWall, next++, wall_waviness), (from + to) / 2.0, y);
  };

  // 바닥 · 천장 (문 밖 복도까지) · 천장 설비
  put(std::make_unique<ParquetFloor>(kWidth, kDepth + kCorridor, next++), kWidth / 2.0, (kDepth - kCorridor) / 2.0);
  put(std::make_unique<AcousticCeiling>(kWidth, kDepth + kCorridor, kCeiling, next++), kWidth / 2.0, (kDepth - kCorridor) / 2.0);
  put(std::make_unique<CeilingGrid>(kWidth, kDepth, kCeiling, next++), kWidth / 2.0, kDepth / 2.0);
  const unsigned light = next++;  // 방 하나의 조명은 같은 모양
  for (const double x : {2.2, 5.5, 8.8}) {
    for (const double y : {2.0, 6.4, 10.8, 15.2}) put(std::make_unique<CeilingLight>(kCeiling, light), x, y);
    for (const double y : {4.2, 8.6, 13.0}) put(std::make_unique<Sprinkler>(kCeiling, next++), x, y, 0.0, 3.0);
  }
  for (const double y : {4.4, 12.8}) {
    put(std::make_unique<CeilingDiffuser>(kCeiling, next++), 5.5, y);
    put(std::make_unique<SmokeDetector>(kCeiling, next++), 4.0, y, 0.0, 5.0);
  }

  // 벽: 서 (사물함) · 동 (화이트보드뿐이다) · 남 (문) · 북 (창) · 복도 건너
  put(std::make_unique<WallSegment>(kDepth + kCorridor, kThick, kCeiling, kWall, next++, wall_waviness), 0.0, (kDepth - kCorridor) / 2.0, kPi / 2.0);
  put(std::make_unique<WallSegment>(kDepth + kCorridor, kThick, kCeiling, kWall, next++, wall_waviness), kWidth, (kDepth - kCorridor) / 2.0, kPi / 2.0);
  const double door = v.chance(0.5) ? 10.0 : 1.0, half = kDoorWidth / 2.0 + kFrame;
  wall(-0.05, door - half, 0.0);
  wall(door + half, kWidth + 0.05, 0.0);
  put(std::make_unique<Solid>(std::vector<SolidPart>{box(0, 0, half, kThick / 2.0, kDoorHeight + 0.05, kCeiling - kDoorHeight - 0.05, kWall).with({"plaster_1", 2.0, 0.08})}, 0.0), door, 0.0);  // 문 위 벽
  put(std::make_unique<Door>(kDoorWidth, kDoorHeight, kThick, next++, Door::Style::SwingLeft, v.uniform(0.0, 1.6)), door, 0.0, kPi);  // 복도 쪽으로 열린다
  wall(-0.05, kWidth + 0.05, -kCorridor);
  constexpr double kWindow = 7.0, kWindowAt = 6.0;
  wall(-0.05, kWindowAt - kWindow / 2.0, kDepth);
  wall(kWindowAt + kWindow / 2.0, kWidth + 0.05, kDepth);
  put(std::make_unique<WindowWall>(kWindow, kCeiling, next++), kWindowAt, kDepth);

  // 동쪽 벽의 화이트보드 셋: 알루미늄 테 · 흰 판 · 펜 받침. 벽에서 3 cm 뿐이라 이 벽은 14 m 가 평면 하나다 (옆을 걸으면 붙잡을 것이 없다 — 실물 172113 이 여기서 밀렸다)
  for (const double y : {4.0, 8.2, 12.4})
    put(std::make_unique<Solid>(std::vector<SolidPart>{box(0, 0, 1.83, 0.012, 0.87, 1.26, {0.72, 0.73, 0.75}, false).rough(roughness::kMetal), box(0, 0.012, 1.8, 0.004, 0.9, 1.2, {0.97, 0.97, 0.98}, false).with({"", 1.0, 0.5}),
                                                        box(0, 0.05, 0.9, 0.04, 0.86, 0.02, {0.72, 0.73, 0.75}, false).rough(roughness::kMetal)}, 0.0),
        kWidth - kThick / 2.0 - 0.015, y + v.uniform(-0.2, 0.2), kPi / 2.0);

  // 나머지 벽과 천장을 끊는 것들: 기둥 · 보 · 매단 빔프로젝터 · 벽걸이 냉방기
  for (const double x : {3.0, 7.6}) put(std::make_unique<WhiteColumn>(kCeiling, next++), x, 0.3);
  put(std::make_unique<WhiteColumn>(kCeiling, next++), 6.0, kDepth - 0.35);
  put(std::make_unique<WhiteColumn>(kCeiling, next++), 0.3, 7.3);
  for (const double y : {5.7, 11.5}) put(std::make_unique<Solid>(std::vector<SolidPart>{box(0, 0, kWidth / 2.0, 0.15, kCeiling - 0.35, 0.35, kWall, false, 0.0, true).rough(roughness::kPaint)}, 0.0), kWidth / 2.0, y);
  put(std::make_unique<Solid>(std::vector<SolidPart>{box(0, 0, 0.17, 0.14, 2.25, 0.12, {0.9, 0.9, 0.9}, false, 0.0, true), cyl(0, 0, 0.02, 2.37, kCeiling - 2.37, {0.7, 0.7, 0.7}, false, true).rough(roughness::kPaint)}, 0.0), 5.5, 3.6, 0.0, 2.0);
  put(std::make_unique<Solid>(std::vector<SolidPart>{box(0, 0, 0.45, 0.12, 2.2, 0.3, {0.95, 0.95, 0.95}, false)}, 0.0), 0.19, 4.0 + v.uniform(-1.0, 1.0), kPi / 2.0);

  // 남쪽 앞: 스크린 · 바퀴 달린 칠판 (제멋대로 돌려 놓는다)
  const auto stand = [&](double half_width, double from, double tall, Color face, double x, double y) {
    put(std::make_unique<Solid>(std::vector<SolidPart>{box(0, 0, half_width, 0.025, from, tall, face).rough(roughness::kPaint), box(-half_width + 0.05, 0, 0.02, 0.02, 0.05, from, {0.3, 0.3, 0.32}).rough(roughness::kPaint), box(half_width - 0.05, 0, 0.02, 0.02, 0.05, from, {0.3, 0.3, 0.32}).rough(roughness::kPaint),
                                                       box(-half_width + 0.05, 0, 0.03, 0.28, 0.0, 0.05, {0.3, 0.3, 0.32}).rough(roughness::kPaint), box(half_width - 0.05, 0, 0.03, 0.28, 0.0, 0.05, {0.3, 0.3, 0.32}).rough(roughness::kPaint)}, 18.0),
        x, y, v.uniform(-0.3, 0.3), 1.0);
  };
  const bool swap = v.chance(0.5);
  stand(1.0, 0.8, 1.2, {0.93, 0.93, 0.94}, swap ? 6.3 : 4.6, 0.72);
  stand(0.62, 1.05, 0.72, {0.04, 0.04, 0.05}, swap ? 4.2 : 6.4, 0.72);

  // 책상 세 묶음 (사이로 사람이 다닌다: y 7.3 · 11): 의자는 남쪽, 위에 모니터나 노트북 (의자 쪽을 본다). 묶음의 북쪽 끝에 칸막이
  for (const double x : {3.3, 5.2, 7.1}) {
    for (const double y : {2.9, 4.4, 5.9, 9.2, 12.9, 14.4}) {
      put(std::make_unique<Desk>(1.2, 0.65, std::array<double, 3>{0.86, 0.78, 0.66}, next++), x, y, 0.0, 1.0);
      put(std::make_unique<OfficeChair>(0.45, next++), x + v.uniform(-0.2, 0.2), y - 0.7, kPi / 2.0, 1.0);
      if (v.chance(0.5)) put(std::make_unique<Monitor>(Desk::kTopHeight, next++), x + v.uniform(-0.25, 0.25), y + 0.12, -kPi / 2.0, 1.0);
      else put(std::make_unique<Laptop>(Desk::kTopHeight, next++), x + v.uniform(-0.25, 0.25), y, -kPi / 2.0, 1.0);
    }
    put(std::make_unique<PosterPartition>(1.2, 1.7, next++), x, v.chance(0.5) ? 9.75 : 14.95, 0.0, 0.3);
    put(std::make_unique<FloorOutlet>(0.5, 0.7, Desk::kTopHeight, next++), x - 0.1, 7.95, 0.0, 1.0);  // 의자 뒤: 선 뚜껑이 의자 (≥ 8.13) 에 안 닿게
  }
  for (const double y : {4.2, 13.8}) put(std::make_unique<PottedPlant>(1.7, next++), 8.3, y, v.uniform(0.0, 6.28), 1.0);

  // 서쪽 벽의 사물함 (6 ~ 8 개) 과 책장. 창 아래 긴 책상과 모니터, 구석의 상자 · 화분
  const int lockers = 6 + v.pick(3);
  for (int i = 0; i < lockers; ++i) put(std::make_unique<Cabinet>(0.45, 0.88, 1.8, next++), kThick / 2.0 + 0.27, 8.6 + 0.9 * i, 0.0);
  for (const double y : {2.6, 5.6}) put(std::make_unique<Bookshelf>(0.35, 1.0, 1.8, next++), kThick / 2.0 + 0.25, y);
  for (const double x : {4.5, 7.5}) {
    put(std::make_unique<Desk>(1.9, 0.6, std::array<double, 3>{0.95, 0.95, 0.94}, next++), x, kDepth - 0.55);
    for (const double dx : {-0.45, 0.45}) put(std::make_unique<Monitor>(Desk::kTopHeight, next++), x + dx, kDepth - 0.5, -kPi / 2.0, 1.0);
  }
  for (int i = 0, n = 2 + v.pick(3); i < n; ++i) put(std::make_unique<CardboardBox>(next++, false, v.uniform(0.35, 0.5), v.uniform(0.3, 0.4), v.uniform(0.3, 0.45)), 1.0 + 0.6 * i, kDepth - 0.4, 0.0, 1.0);
  put(std::make_unique<PottedPlant>(1.1, next++), door > 5.0 ? 0.5 : 10.4, 0.6, v.uniform(0.0, 6.28), 1.0);
}

}  // namespace srf_simulator::worlds
