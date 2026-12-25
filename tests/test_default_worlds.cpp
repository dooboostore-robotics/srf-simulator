// 기본으로 주는 월드 모두: 놓인 물건이 서로 파고들어 있지 않고, 처음 1 초에 밀려나지 않는다
#include <filesystem>

#include <mujoco/mujoco.h>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp"
#include "srf_simulator/world.hpp"
#include "srf_simulator/worlds/arena_world.hpp"
#include "srf_simulator/worlds/brick_room_world.hpp"
#include "srf_simulator/worlds/classroom_world.hpp"
#include "srf_simulator/worlds/coworking_world.hpp"
#include "srf_simulator/worlds/maze_world.hpp"
#include "srf_simulator/worlds/office_world.hpp"
#include "srf_simulator/worlds/recycling_facility_world.hpp"
#include "srf_simulator/worlds/room_world.hpp"
#include "srf_simulator/worlds/town_world.hpp"
#include "test_framework.hpp"

namespace {

using namespace srf_simulator;

void settles(const std::string& name, World& world) {
  world.step(0.002);
  if (world.physics() == nullptr || world.physics()->model() == nullptr) return void(std::printf("  %s: 물리가 없다\n", name.c_str()));
  const auto* model = world.physics()->model();
  const auto* data = world.physics()->data();
  std::map<int, std::string> names;
  std::map<const Solid*, std::array<double, 3>> placed;
  for (const auto& object : world.objects()) {
    const auto* solid = dynamic_cast<const Solid*>(object.get());
    if (solid == nullptr || solid->body.empty() || solid->is_static || solid->parent() != nullptr) continue;
    names[world.physics()->body(solid->body)] = solid->name + " (" + solid->kind() + ")";
    const auto config = solid->config();
    if (!config.path) placed[solid] = {solid->pose.x, solid->pose.y, solid->z};
  }
  const auto who = [&](int geom) { const auto it = geom < 0 ? names.end() : names.find(model->body_rootid[model->geom_bodyid[geom]]); return it == names.end() ? std::string(mj_id2name(model, mjOBJ_GEOM, geom) != nullptr ? mj_id2name(model, mjOBJ_GEOM, geom) : "이름 없는 형상") + " @ " + std::to_string(data->geom_xpos[3 * geom]) + " " + std::to_string(data->geom_xpos[3 * geom + 1]) + " " + std::to_string(data->geom_xpos[3 * geom + 2]) : it->second; };
  int inside = 0, pushed = 0;
  for (int i = 0; i < data->ncon; ++i) {
    const auto& contact = data->contact[i];
    if (contact.dist > -0.005) continue;
    ++inside, std::printf("  %s: %s 와 %s 가 %.1f mm 겹쳤다\n", name.c_str(), who(contact.geom[0]).c_str(), who(contact.geom[1]).c_str(), -1000.0 * contact.dist);
  }
  for (int i = 0; i < 100; ++i) world.step(0.01);
  for (const auto& [solid, at] : placed) {
    const double moved = std::hypot(solid->pose.x - at[0], solid->pose.y - at[1]);
    if (moved < 0.02 || solid->z > 0.5) continue;  // 벨트 위의 것은 간다
    ++pushed, std::printf("  %s: %s 가 %.0f mm 밀려났다\n", name.c_str(), solid->name.c_str(), 1000.0 * moved);
  }
  CHECK_EQ(0, inside);
  CHECK_EQ(0, pushed);
}

template <class Made, class... Options>
void built(const std::string& name, Options... options) {
  Made world(options...);
  settles(name, world);
}

}  // namespace

SRF_TEST(default_worlds_place_nothing_inside_another) {
  using namespace worlds;
  built<ArenaWorld>("arena"), built<BrickRoomWorld>("brick_room"), built<ClassroomWorld>("classroom"), built<CoworkingWorld>("coworking");
  built<MazeWorld>("maze", 10, 42U, 0.0), built<OfficeWorld>("office"), built<RecyclingFacilityWorld>("recycling_facility"), built<RoomWorld>("room"), built<TownWorld>("town");
  const auto packages = with_simulator_package({});
  for (const auto& file : std::filesystem::directory_iterator(packages.at("srf_simulator") + "/worlds")) {
    if (file.path().extension() != ".yaml") continue;
    auto config = WorldConfig::load(file.path().string(), packages);
    if (!config.seed) config.seed = Seed::parse("1");
    World world(config, [](const ObjectConfig& robot, const RobotConfig&) { return std::make_unique<robots::robotis::TurtleBot3Manipulation>(robot); }, library_generators());
    settles(file.path().stem().string(), world);
  }
}
