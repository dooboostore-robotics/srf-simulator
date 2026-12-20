#include "srf_simulator/worlds/town_world.hpp"

#include "srf_simulator/objects/barrel/barrel.hpp"
#include "srf_simulator/objects/crate/crate.hpp"
#include "srf_simulator/objects/gable_house/gable_house.hpp"
#include "srf_simulator/objects/hedge/hedge.hpp"
#include "srf_simulator/objects/hot_air_balloon/hot_air_balloon.hpp"
#include "srf_simulator/objects/shop_block/shop_block.hpp"
#include "srf_simulator/objects/street_lamp/street_lamp.hpp"
#include "srf_simulator/objects/tower_block/tower_block.hpp"
#include "srf_simulator/objects/town_ground/town_ground.hpp"
#include "srf_simulator/objects/water_tank/water_tank.hpp"

namespace srf_simulator::worlds {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

TownWorld::TownWorld() { balloon_ = add_town(*this); }

WorldObject* add_town(World& world) {
  world.enable_physics();
  const auto put = [&](std::unique_ptr<WorldObject> object, double x, double y, double yaw = 0.0) {
    return world.add(std::move(object), srf_engine::msgs::Pose2D{x, y, yaw});
  };
  put(std::make_unique<TownGround>(12.0, 12.0), 0.0, 0.0);
  // 둘레 울타리 (북 · 남 · 동 · 서)
  put(std::make_unique<Hedge>(11.7, 0.4, 0.1, 101), 0.0, 5.8);
  put(std::make_unique<Hedge>(11.7, 0.4, 0.1, 102), 0.0, -5.8);
  put(std::make_unique<Hedge>(11.5, 0.4, 0.1, 103), 5.8, 0.0, kPi / 2.0);
  put(std::make_unique<Hedge>(11.5, 0.4, 0.1, 104), -5.8, 0.0, kPi / 2.0);
  // 박공지붕 집 넷
  put(std::make_unique<GableHouse>(2.0, 1.6, 1.2, 0.6, 111), 2.3, 2.2);
  put(std::make_unique<GableHouse>(2.0, 1.4, 1.0, 0.5, 112), -4.2, 4.4);
  put(std::make_unique<GableHouse>(2.2, 1.6, 1.2, 0.7, 113), -2.6, -2.4);
  put(std::make_unique<GableHouse>(1.8, 1.4, 1.0, 0.5, 114), -4.3, -4.5);
  // 빌딩 셋 (창 무늬)
  put(std::make_unique<TowerBlock>(1.4, 1.4, 5.0, 121), 4.3, 4.1);
  put(std::make_unique<TowerBlock>(1.8, 1.8, 3.5, 122), -2.6, 2.6);
  put(std::make_unique<TowerBlock>(2.0, 1.6, 6.0, 123), 2.7, -2.8);
  // 낮은 상가 · 물탱크 · 상자 · 드럼통
  put(std::make_unique<ShopBlock>(1.4, 1.8, 0.9, 131), 4.5, -2.2);
  put(std::make_unique<WaterTank>(0.5, 1.2, 132), 4.3, -4.5);
  put(std::make_unique<Crate>(0.5, 0.3, 133), -4.6, 1.6);
  put(std::make_unique<Crate>(0.5, 0.25, 134), 1.6, -4.6);
  put(std::make_unique<Barrel>(0.15, 0.35, 135), -1.4, 4.6);
  // 네거리 가로등 넷 (보도 모서리)
  put(std::make_unique<StreetLamp>(1.6, 141), 0.95, 0.95);
  put(std::make_unique<StreetLamp>(1.6, 142), -0.95, 0.95);
  put(std::make_unique<StreetLamp>(1.6, 143), 0.95, -0.95);
  put(std::make_unique<StreetLamp>(1.6, 144), -0.95, -0.95);
  // 네거리 위의 열기구 (풍선 가운데 3.55 m · 반지름 0.7 m)
  return put(std::make_unique<HotAirBalloon>(0.7, 3.55, 151), 0.0, 0.0);
}

}  // namespace srf_simulator::worlds
