#include "srf_simulator/worlds/brick_room_world.hpp"

#include "srf_simulator/objects/barrel/barrel.hpp"
#include "srf_simulator/objects/bookshelf/bookshelf.hpp"
#include "srf_simulator/objects/brick_wall/brick_wall.hpp"
#include "srf_simulator/objects/crate/crate.hpp"
#include "srf_simulator/objects/grass_hill/grass_hill.hpp"
#include "srf_simulator/objects/poster_partition/poster_partition.hpp"
#include "srf_simulator/objects/ramp/ramp.hpp"
#include "srf_simulator/objects/rug/rug.hpp"
#include "srf_simulator/objects/slat_partition/slat_partition.hpp"
#include "srf_simulator/objects/striped_pillar/striped_pillar.hpp"
#include "srf_simulator/objects/stool/stool.hpp"
#include "srf_simulator/objects/wavy_floor/wavy_floor.hpp"

namespace srf_simulator::worlds {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

BrickRoomWorld::BrickRoomWorld() { add_brick_room(*this); }

void add_brick_room(World& world) {
  world.enable_physics();
  const auto put = [&](std::unique_ptr<WorldObject> object, double x, double y, double yaw = 0.0) {
    world.add(std::move(object), srf_engine::msgs::Pose2D{x, y, yaw});
  };
  // 바닥: 서쪽 마루 (x −1 ~ 1.5) · 동쪽 타일 (x 1.5 ~ 4). 물결은 월드 좌표로 맞춘다
  put(std::make_unique<WavyFloor>(2.5, 4.0, "floor_2", 1.6, 0.25, 0.5, 201), 0.25, 0.5);
  put(std::make_unique<WavyFloor>(2.5, 4.0, "tile_floor.png", 0.3, 2.75, 0.5, 202), 2.75, 0.5);
  // 벽돌 벽 넷 (높이 50 cm)
  put(std::make_unique<BrickWall>(5.1, 0.05, 0.5, 211), 1.5, -1.525);
  put(std::make_unique<BrickWall>(5.1, 0.05, 0.5, 212), 1.5, 2.525);
  put(std::make_unique<BrickWall>(4.0, 0.05, 0.5, 213), -1.025, 0.5, kPi / 2.0);
  put(std::make_unique<BrickWall>(4.0, 0.05, 0.5, 214), 4.025, 0.5, kPi / 2.0);
  // 칸막이: 북쪽에서 내려온 포스터 칠벽 · 남쪽에서 올라온 나무 살
  put(std::make_unique<PosterPartition>(1.7, 0.5, 221), 1.5, 1.65, kPi / 2.0);
  put(std::make_unique<SlatPartition>(1.5, 0.5, 222), 2.8, -0.75, kPi / 2.0);
  // 가구 · 소품
  put(std::make_unique<Bookshelf>(0.8, 0.3, 0.5, 231), 0.0, 2.35);
  put(std::make_unique<Crate>(0.4, 0.4, 232), 3.6, 2.0);
  put(std::make_unique<Crate>(0.3, 0.1, 233), 1.2, -0.7);
  put(std::make_unique<StripedPillar>(0.08, 0.5, 234), 2.2, 0.9);
  put(std::make_unique<Barrel>(0.15, 0.35, 235), 3.5, -0.9);
  put(std::make_unique<Stool>(0.12, 0.09, 236), 0.6, -1.0);
  // 언덕 · 경사로 (바퀴로 못 넘는 턱)
  put(std::make_unique<GrassHill>(0.30, 0.12, 241), 2.1, -0.9);
  put(std::make_unique<Ramp>(0.6, 0.4, 0.10, 242), 0.3, 1.6);
  // 러그 (바닥 위 천, 화면만)
  put(std::make_unique<Rug>(1.0, 0.7, 1.0, 0.3, 251), 1.0, 0.3);
}

}  // namespace srf_simulator::worlds
