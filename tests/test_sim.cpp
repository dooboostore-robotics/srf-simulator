#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_localization/nodes/diff_drive_odometry_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_simulator/objects/acrylic_wall/acrylic_wall.hpp"
#include "srf_simulator/objects/hot_air_balloon/hot_air_balloon.hpp"
#include "srf_simulator/objects/striped_pillar/striped_pillar.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/worlds/arena_world.hpp"
#include "srf_simulator/worlds/brick_room_world.hpp"
#include "srf_simulator/worlds/town_world.hpp"
#include "srf_simulator/objects/coca_cola_can/coca_cola_can.hpp"
#include "srf_simulator/objects/carpet_floor/carpet_floor.hpp"
#include "srf_simulator/objects/emong_carton/emong_carton.hpp"
#include "srf_simulator/objects/floor_tape/floor_tape.hpp"
#include "srf_simulator/objects/pokemon_soda_bottle/pokemon_soda_bottle.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/render/textures.hpp"
#include "srf_simulator/objects/solid/texture_path.hpp"
#include "srf_simulator/simulator.hpp"
#include "srf_simulator/worlds/maze_world.hpp"
#include "srf_simulator/worlds/recycling_facility_world.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/robots/drone/drone.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_waffle_pi/turtlebot3_waffle_pi.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/time/time.hpp"

#include "test_framework.hpp"

namespace {

class Bridge final : public srf_engine::Node {
 public:
  Bridge(srf_engine::Context& context, srf_simulator::robots::robotis::TurtleBot3WafflePi& robot)
      : Node(context, "TestBridge"), robot_(robot) {
    robot_.set_scan_callback([this](const srf_engine::msgs::LaserScan& scan) {
      publish("scan", scan, srf_engine::QOS_SENSOR_DATA);
    });
    robot_.set_imu_callback([this](const srf_engine::msgs::Imu& imu) {
      publish("imu", imu, srf_engine::QOS_SENSOR_DATA);
    });
    timer_ = create_timer(0.05, [this] {
      const auto positions = robot_.joint_positions();
      srf_engine::msgs::JointState state;
      state.header.stamp = now();
      for (const auto& [name, position] : positions) {
        state.name.push_back(name);
        state.position.push_back(position);
      }
      publish(srf_engine::JOINT_STATES_TOPIC_NAME, std::move(state));
    });
  }

 private:
  srf_simulator::robots::robotis::TurtleBot3WafflePi& robot_;
  srf_engine::Timer timer_;
};

class Recorder final : public srf_engine::Node {
 public:
  explicit Recorder(srf_engine::Context& context) : Node(context, "Recorder") {
    subscribe<srf_engine::msgs::Odometry>("odom", [this](const srf_engine::msgs::Odometry& message) {
      std::lock_guard<std::mutex> lock(mutex_);
      odom = message;
    });
    subscribe<srf_engine::msgs::Odometry>("odometry/filtered", [this](const srf_engine::msgs::Odometry& message) {
      std::lock_guard<std::mutex> lock(mutex_);
      filtered = message;
    });
    subscribe<srf_engine::msgs::LaserScan>("scan", [this](const srf_engine::msgs::LaserScan& message) {
      std::lock_guard<std::mutex> lock(mutex_);
      scan = message;
    });
    subscribe<srf_engine::msgs::Imu>("imu", [this](const srf_engine::msgs::Imu& message) {
      std::lock_guard<std::mutex> lock(mutex_);
      imu = message;
    });
  }
  ~Recorder() override { shutdown(); }

  std::optional<srf_engine::msgs::Odometry> odom;
  std::optional<srf_engine::msgs::Odometry> filtered;
  std::optional<srf_engine::msgs::LaserScan> scan;
  std::optional<srf_engine::msgs::Imu> imu;

 private:
  std::mutex mutex_;
};

}  // namespace

SRF_TEST(world_rays_and_straight_motion) {
  srf_simulator::worlds::MazeWorld world(0);
  auto robot_holder = std::make_unique<srf_simulator::robots::robotis::TurtleBot3WafflePi>();
  // (0.28, 0)의 노란 graspable 퍽을 피해 (0, 0.5)에서 +x로 출발한다.
  auto* actual = static_cast<srf_simulator::robots::robotis::TurtleBot3WafflePi*>(
      world.add(std::move(robot_holder), srf_engine::msgs::Pose2D{0.0, 0.5, 0.0}));
  const double ahead = world.ray_distance(0.0, 0.5, 0.0);
  CHECK(std::isfinite(ahead));
  CHECK(ahead > 0.5);
  CHECK(ahead < 2.3);
  actual->set_command(srf_engine::msgs::Twist{{0.2, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 120; ++i) {
    world.step(1.0 / 60.0);  // 2초
  }
  CHECK_NEAR(0.4, actual->pose.x, 0.02);
  CHECK_NEAR(0.5, actual->pose.y, 0.02);
  CHECK_NEAR(0.0, actual->pose.theta, 0.02);
}

SRF_TEST(simulation_publishes_scan_imu_odom_and_filtered) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);

  srf_simulator::worlds::MazeWorld world(0, 7);
  auto robot_holder = std::make_unique<srf_simulator::robots::robotis::TurtleBot3WafflePi>(true, 7);
  auto* robot = static_cast<srf_simulator::robots::robotis::TurtleBot3WafflePi*>(world.add(std::move(robot_holder)));

  Bridge bridge(context, *robot);
  srf_localization::DiffDriveOdometryNode odometry(context, "odom_node", {{"publish_tf", false}});
  srf_localization::EkfNode ekf(context, "ekf",
                        {{"odom0", std::string("odom")},
                         {"odom0_config", [] {
                            std::vector<bool> config(15, false);
                            config[6] = true;
                            config[11] = true;
                            return config;
                          }()},
                         {"imu0", std::string("imu")},
                         {"imu0_config", [] {
                            std::vector<bool> config(15, false);
                            config[11] = true;
                            return config;
                          }()},
                         {"publish_tf", true}});
  Recorder recorder(context);

  robot->set_command(srf_engine::msgs::Twist{{0.15, 0.0, 0.0}, {0.0, 0.0, 0.4}});
  for (int i = 0; i < 300; ++i) {  // 5초
    world.step(1.0 / 60.0);
    time_source->set(world.time());
  }

  CHECK(recorder.odom.has_value());
  CHECK(recorder.filtered.has_value());
  CHECK(recorder.scan.has_value());
  CHECK(recorder.imu.has_value());
  if (recorder.scan) {
    CHECK_EQ(360u, recorder.scan->ranges.size());
    bool finite = false;
    for (float range : recorder.scan->ranges) {
      finite = finite || std::isfinite(range);
    }
    CHECK(finite);
  }
  if (recorder.odom && recorder.filtered) {
    const double odom_error = std::hypot(recorder.odom->pose.pose.position.x - robot->pose.x,
                                         recorder.odom->pose.pose.position.y - robot->pose.y);
    const double filtered_error = std::hypot(recorder.filtered->pose.pose.position.x - robot->pose.x,
                                             recorder.filtered->pose.pose.position.y - robot->pose.y);
    CHECK(odom_error < 2.0);
    CHECK(filtered_error < 1.5);
    CHECK_EQ(0u, odometry.jumps());
  }
  time_source->set(world.time() + 0.01);
  context.shutdown();
}

SRF_TEST(drone_hovers_flies_over_low_walls_and_stops_at_tall_ones) {
  srf_simulator::World world;
  world.add_wall({0.6, 0.0, 0.05, 1.0, 0.10});  // 낮은 턱 (10 cm): 30 cm 로 나는 드론은 넘어간다
  world.add_wall({1.6, 0.0, 0.05, 1.0, 1.00});  // 높은 벽: 막힌다
  auto* drone = static_cast<srf_simulator::robots::Drone*>(world.add(std::make_unique<srf_simulator::robots::Drone>()));
  std::optional<srf_engine::msgs::Odometry> odom;
  drone->set_odom_callback([&](const srf_engine::msgs::Odometry& m) { odom = m; });
  for (int i = 0; i < 200; ++i) world.step(0.01);  // 2 s: 뜬다
  CHECK_NEAR(0.3, drone->z, 1e-6);
  CHECK_NEAR(0.0, drone->pose.x, 1e-9);
  drone->set_command({{0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 600; ++i) world.step(0.01);  // 6 s 를 앞으로: 턱은 넘고 벽 앞에서 선다
  CHECK_NEAR(1.55 - srf_simulator::robots::Drone::kBodyRadius, drone->pose.x, 1e-3);
  CHECK(odom.has_value());
  if (odom) {
    CHECK_NEAR(0.3, odom->pose.pose.position.z, 1e-6);
    CHECK(odom->pose.pose.position.x > 1.5);  // 추정은 명령대로 쌓인다 (벽에 막힌 것을 모른다)
  }
  drone->set_command({{0.0, 0.0, 0.2}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 100; ++i) world.step(0.01);  // 1 s 를 0.2 m/s 로 오른다
  CHECK_NEAR(0.5, drone->z, 1e-3);
}

SRF_TEST(turtlebot3_manipulation_arm_follows_targets_without_physics) {
  srf_simulator::World world;  // 물리 없는 월드: 바닥은 기구학, 팔은 명령한 곳에 그대로 (수동은 1.2 rad/s 로 따라간다)
  auto* robot = static_cast<srf_simulator::robots::robotis::TurtleBot3Manipulation*>(
      world.add(std::make_unique<srf_simulator::robots::robotis::TurtleBot3Manipulation>(), srf_engine::msgs::Pose2D{1.0, 2.0, 0.0}));
  CHECK(robot->joint_positions().count("joint1") == 1 && robot->joint_positions().count("wheel_left_joint") == 1);
  robot->set_arm_target({0.5, 0.0, 0.0, 0.0, 0.0});
  world.step(0.1);
  CHECK_NEAR(0.12, robot->joint_positions().at("joint1"), 1e-9);
  for (int i = 0; i < 100; ++i) world.step(0.01);
  CHECK_NEAR(0.5, robot->joint_positions().at("joint1"), 1e-9);
  robot->set_command({{0.1, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 100; ++i) world.step(0.01);
  CHECK_NEAR(1.1, robot->pose.x, 1e-6);
}

SRF_TEST(turtlebot3_manipulation_drives_and_moves_its_arm_in_physics) {
  srf_simulator::World world;
  world.enable_physics();  // URDF → MuJoCo 몸: 바퀴 속도 모터로 굴러가고 팔은 위치 모터로 따라간다
  auto* robot = static_cast<srf_simulator::robots::robotis::TurtleBot3Manipulation*>(
      world.add(std::make_unique<srf_simulator::robots::robotis::TurtleBot3Manipulation>(), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0}));
  robot->set_arm_target({0.5, -1.0, 0.7, 0.3, 0.0});
  for (int i = 0; i < 1000; ++i) world.step(0.002);  // 2 s: 바퀴에 내려앉고 팔이 자리에 간다
  CHECK_NEAR(0.5, robot->joint_positions().at("joint1"), 0.05);
  CHECK_NEAR(-1.0, robot->joint_positions().at("joint2"), 0.05);
  CHECK_NEAR(0.0, robot->pose.x, 0.01);
  robot->set_command({{0.1, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 1000; ++i) world.step(0.002);  // 2 s 를 0.1 m/s
  CHECK(robot->pose.x > 0.12 && robot->pose.x < 0.25);
  CHECK_NEAR(0.0, robot->pose.y, 0.02);
}

// 조합 URDF 의 바닥 · 팔 부분은 두 부품 URDF 와 같아야 한다 (팔을 달 때 바뀌는 것은 LDS 자리 하나)
SRF_TEST(robot_descriptions_compose_the_parts) {
  const auto base = srf_engine::parse_urdf(srf_simulator::robots::robot_description("robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf"));
  const auto arm = srf_engine::parse_urdf(srf_simulator::robots::robot_description("robotis/open_manipulator_x_description/urdf/open_manipulator_x.urdf"));
  const auto combo = srf_engine::parse_urdf(srf_simulator::robots::robot_description("robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"));
  const auto find = [&](const std::string& name) -> const srf_engine::UrdfJoint* {
    for (const auto& joint : combo.joints) {
      if (joint.name == name) return &joint;
    }
    return nullptr;
  };
  for (const auto* part : {&base, &arm}) {
    for (const auto& joint : part->joints) {
      const auto* same = find(joint.name);
      CHECK(same != nullptr);
      if (same == nullptr) continue;
      CHECK(same->parent == joint.parent && same->child == joint.child && same->type == joint.type);
      for (int k = 0; k < 3; ++k) {
        if (joint.name != "scan_joint" || k != 0) CHECK_NEAR(joint.xyz[k], same->xyz[k], 1e-9);
        CHECK_NEAR(joint.rpy[k], same->rpy[k], 1e-9);
      }
      CHECK_NEAR(joint.lower, same->lower, 1e-9);
      CHECK_NEAR(joint.upper, same->upper, 1e-9);
    }
  }
  CHECK_NEAR(-0.024, find("scan_joint")->xyz[0], 1e-9);
  const auto* mount = find("base_fixed");
  CHECK(mount != nullptr && mount->parent == "base_link" && mount->child == "link1");
  CHECK_EQ(base.joints.size() + arm.joints.size() + 1, combo.joints.size());
}

SRF_TEST(simulation_runner_steps_world) {
  srf_simulator::worlds::MazeWorld world(0, 3);
  srf_simulator::SimulationRunner runner(world, 120.0);
  std::atomic<int> steps{0};  // runner 스레드가 올리고 여기서 읽는다
  runner.add_listener([&](srf_simulator::World&) { ++steps; });
  runner.step_once();
  CHECK_EQ(1, steps);
  CHECK_NEAR(1.0 / 120.0, world.time(), 1e-12);
  runner.start();
  while (steps < 5) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  runner.stop();
  CHECK(steps >= 5);
}

SRF_TEST(simulation_runner_post_runs_on_step_thread) {
  srf_simulator::World world;
  auto object = std::make_unique<srf_simulator::WorldObject>();
  object->radius = 0.02;
  object->height = 0.12;
  object->movable = true;
  auto* puck = world.add(std::move(object), srf_engine::msgs::Pose2D{0.28, 0.0, 0.0});
  srf_simulator::SimulationRunner runner(world, 120.0);
  runner.post([](srf_simulator::World& current) {
    current.objects().front()->pose.x = 1.25;
  });
  runner.step_once();
  CHECK_NEAR(1.25, puck->pose.x, 1e-12);
}

SRF_TEST(simulator_uses_injected_world_and_robot) {
  srf_engine::Context context;
  srf_simulator::worlds::MazeWorld world(0, 42);
  auto robot_holder = std::make_unique<srf_simulator::robots::robotis::TurtleBot3WafflePi>(false, 42);
  auto* robot = static_cast<srf_simulator::robots::robotis::TurtleBot3WafflePi*>(world.add(std::move(robot_holder)));
  srf_simulator::Simulator simulator(context, world, *robot,
                                        srf_simulator::SimulatorOptions{100.0});
  robot->set_command(srf_engine::msgs::Twist{{0.16, 0.0, 0.0}, {0.0, 0.0, 0.28}});
  CHECK_NEAR(0.16, simulator.robot().state().command.linear.x, 1e-9);
  CHECK_NEAR(0.28, simulator.robot().state().command.angular.z, 1e-9);
  simulator.runner().step_once();
  const auto snapshot = simulator.snapshots().latest();
  CHECK(snapshot != nullptr);
  if (snapshot) {
    CHECK_NEAR(world.time(), snapshot->time, 1e-12);
    CHECK_NEAR(robot->pose.x, snapshot->robot_pose.x, 1e-12);
  }
  context.shutdown();
}

// 기본 물건 (캔 · PET · 우유팩 · 아크릴 벽판) 은 윗면 · 아랫면이 닫혀 있다: 바로 위 · 바로 아래 30 cm 에서 본 가운데 깊이가
//   물건 겉면 (윗면 · 바닥) 이어야 한다 — 면이 비면 속을 지나 반대쪽 안쪽 면까지 깊이가 길어진다
SRF_TEST(builtin_objects_are_closed_top_and_bottom) {
  using namespace srf_simulator;
  const auto depth_at_center = [](const Solid& object, double eye_z, double target_z) {
    std::vector<RobotVisual> visuals;
    object.visuals(visuals);
    for (auto& v : visuals) v.opacity = 1.0, v.texture.clear();  // 모양만 본다 (투명 PET 는 깊이 카메라에 안 잡힌다 — 실제 D435 처럼)
    std::vector<render::Instance> instances;
    render::add_visual_instances(visuals, -1, instances);
    render::Camera camera;
    camera.width = 64, camera.height = 64;
    camera.set_fov(0.5);
    camera.world_from_optical = render::Pose::scale_free_look({0.0005, 0.0, eye_z}, {0.0, 0.0, target_z});
    render::Frame frame;
    render::RenderOptions options;
    options.supersample = 1;
    render::render(camera, instances, render::Lighting{}, frame, options);
    return frame.depth_mm[32 * 64 + 32] / 1000.0;
  };
  const CocaColaCan can;
  const CocaColaCan crushed(true, 7);
  const PokemonSodaBottle bottle;
  const PokemonSodaBottle bare(true, false, 0.5, 3);
  const EmongCarton carton(EmongCarton::Flavor::Matcha, true, 5);
  const AcrylicWall wall(0.5, 0.3, 0.02);
  const StripedPillar pillar;  // 줄무늬 기둥 (원기둥 · 윗뚜껑 · 받침 판)
  for (const Solid* object : std::initializer_list<const Solid*>{&can, &crushed, &bottle, &bare, &carton, &wall, &pillar}) {
    const double top = depth_at_center(*object, object->height + 0.3, object->height / 2);
    const double bottom = depth_at_center(*object, -0.3, object->height / 2);
    CHECK_NEAR(top, 0.3, 0.007);  // 캔 뚜껑 판은 이음 테보다 약 6 mm 들어갔다 (countersink)
    CHECK(bottom > 0.29 && bottom < 0.31);  // 캔 · PET 바닥은 가운데가 5 mm 까지 들어갔다
  }
}

// 분리수거 시설 월드: 벽 · 수거함은 물리와 진실 지도에, 카펫 · 테이프는 그림에만 들어간다. 박스는 물체로 더하고 뺀다
SRF_TEST(recycling_facility_world_builds_walls_bins_and_boxes) {
  using namespace srf_simulator;
  const CarpetFloor floor(4.4, 4.0, 1, 0);
  std::vector<RobotVisual> carpet;
  floor.visuals(carpet);
  CHECK(carpet.size() == 1 && carpet[0].type == RobotVisualType::Mesh && carpet[0].texture.find("carpet_floor") != std::string::npos);
  const FloorTape tape(2.4, 2.0, 1, 0.012, 0, 1);
  std::vector<RobotVisual> strips;
  tape.visuals(strips);
  CHECK(strips.size() == 4);

  worlds::RecyclingFacilityWorld world;
  CHECK(world.physics() != nullptr);
  CHECK(world.walls().size() > 20);  // 벽판 · 기둥 · 수거함 벽
  CHECK(world.obstacles().empty());
  CHECK(world.add_obstacle(1.0, 0.8, 0.3));
  std::mt19937 rng(7);
  world.place_obstacles(2, rng);
  CHECK(world.obstacles().size() == 2);
  CHECK(world.remove_obstacle(0));
  CHECK(world.obstacles().size() == 1);
  // 진실 지도: 남쪽 바깥 벽 (y 0.05) 칸은 점유, 가운데 빈 칸은 비점유 (박스는 지도에 안 든다)
  const auto grid = world.truth_map(0.05);
  const auto cell = [&](double x, double y) {
    return grid.data[static_cast<std::size_t>((y + 0.5) / 0.05) * grid.info.width + static_cast<std::size_t>((x + 0.5) / 0.05)];
  };
  CHECK(cell(0.4, 0.05) == 100);
  CHECK(cell(1.2, 0.8) == 0);
  std::vector<render::Instance> instances;
  world.add_render_instances(instances, true);
  CHECK(instances.size() > 30);
}

// 상자는 어떤 로봇의 자리에도 놓이지 않는다 (예전에는 이름이 "waffle_pi_arm" 인 로봇만 피했다)
SRF_TEST(recycling_boxes_stay_clear_of_any_robot) {
  using namespace srf_simulator;
  worlds::RecyclingFacilityWorld world;
  const auto* robot = world.add(std::make_unique<robots::robotis::TurtleBot3WafflePi>(), srf_engine::msgs::Pose2D{1.2, 1.0, 0.0});
  double nearest = 10.0;
  for (unsigned seed = 0; seed < 50; ++seed) {
    std::mt19937 rng(seed);
    world.place_obstacles(2, rng);
    for (const auto& box : world.obstacles()) nearest = std::min(nearest, std::hypot(box.x - robot->pose.x, box.y - robot->pose.y));
  }
  CHECK(nearest < 10.0);  // 놓기는 했다
  CHECK(nearest >= 0.45);
}

// 제공 월드 (마을 · 벽돌 방 · 경기장): 물리 (MuJoCo) 로 모델이 컴파일되고, 물체가 든다
SRF_TEST(provided_worlds_build_with_physics) {
  using namespace srf_simulator;
  worlds::TownWorld town;
  worlds::BrickRoomWorld room;
  worlds::ArenaWorld arena;
  for (World* world : std::initializer_list<World*>{&town, &room, &arena}) {
    CHECK(world->physics() != nullptr);
    CHECK(world->objects().size() > 10);
    world->step(0.01);  // 첫 걸음에 몸을 컴파일한다 (형상 이름 · 충돌 짝이 맞아야 한다)
    CHECK(world->physics()->model() != nullptr);
  }
}

// 광선: 벽돌 방에서 남쪽 벽 (y −1.5) 과 북쪽 칸막이 (x 1.5, y 0.8) 가 닿는 거리 — 물리 형상이 자리에 맞게 놓였다
SRF_TEST(brick_room_ray_hits_wall_and_partition) {
  using namespace srf_simulator;
  worlds::BrickRoomWorld room;
  room.step(0.01);
  const RaySnapshot rays(*room.physics());
  const std::array<unsigned char, 6> groups{1, 0, 1, 0, 0, 0};  // 환경 · 낮은 턱
  CHECK_NEAR(1.5, rays.ray({1.5, 0.0, 0.2}, {0.0, -1.0, 0.0}, groups), 0.02);
  CHECK_NEAR(0.8, rays.ray({1.5, 0.0, 0.2}, {0.0, 1.0, 0.0}, groups), 0.03);
  CHECK(std::isinf(rays.ray({1.5, 0.0, 0.2}, {0.0, 1.0, 0.0}, {0, 0, 0, 0, 0, 0})));  // 본 그룹이 없으면 아무것도 안 맞는다
}

// 열기구: 화면에서 옮긴다 (자리 · 높이). 바구니가 땅에 닿지 않게 높이는 반지름 + 0.6 m 밑으로 안 내려간다. 물리 몸은 없다 (드론이 지난다)
SRF_TEST(town_balloon_moves_and_stays_airborne) {
  using namespace srf_simulator;
  worlds::TownWorld town;
  WorldObject* balloon = town.balloon();
  CHECK(balloon != nullptr && !balloon->is_static && balloon->body.empty());
  std::vector<RobotVisual> visuals;
  balloon->visuals(visuals);
  CHECK(visuals.size() == 6);  // 풍선 · 바구니 · 줄 넷
  balloon->move_to(srf_engine::msgs::Pose2D{1.0, 2.0, 0.0}, 3.0);
  CHECK_NEAR(1.0, balloon->pose.x, 1e-12);
  CHECK_NEAR(3.0, balloon->z, 1e-12);
  balloon->move_to(srf_engine::msgs::Pose2D{1.0, 2.0, 0.0}, 0.1);
  CHECK(balloon->z >= 0.7 + 0.6 - 1e-12);
}


// 그림 대비: 0.7 사본은 RGB 평균은 같고 흩어짐 (분산) 이 줄어든다 (약 0.49 배). 같은 (그림, 대비) 는 한 벌만 만든다. 1 은 원본
SRF_TEST(texture_contrast_keeps_mean_and_shrinks_spread) {
  using namespace srf_simulator;
  const std::string path = texture_path("carpet_floor");
  const auto source = textures::get(path);
  CHECK(textures::contrast(path, 1.0F) == source);
  const auto soft = textures::contrast(path, 0.7F);
  CHECK(soft != source);
  CHECK(textures::contrast(path, 0.7F) == soft);
  const auto stats = [](const render::Texture& t) {
    const std::size_t n = t.rgba.size() / 4;
    double mean = 0.0, var = 0.0;
    for (std::size_t i = 0; i < n; ++i) mean += t.rgba[i * 4];
    mean /= static_cast<double>(n);
    for (std::size_t i = 0; i < n; ++i) var += (t.rgba[i * 4] - mean) * (t.rgba[i * 4] - mean);
    return std::pair<double, double>{mean, var / static_cast<double>(n)};
  };
  const auto [mean0, var0] = stats(*source);
  const auto [mean1, var1] = stats(*soft);
  CHECK_NEAR(mean1, mean0, 1.0);
  CHECK(var1 < var0 * 0.6);
}

// 토크를 끈 팔은 처지고 명령을 듣지 않는다. 다시 켜면 그때 자세를 지킨다. 토크를 끈 바퀴는 속도 명령에 구르지 않는다
SRF_TEST(turtlebot3_manipulation_torque_off_and_on) {
  srf_simulator::World world;
  world.enable_physics();
  auto* robot = static_cast<srf_simulator::robots::robotis::TurtleBot3Manipulation*>(
      world.add(std::make_unique<srf_simulator::robots::robotis::TurtleBot3Manipulation>(), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0}));
  robot->set_manual_arm(false);
  const auto run = [&](double seconds) { for (int i = 0; i < static_cast<int>(seconds * 100.0); ++i) world.step(0.01); };
  const std::vector<double> up{0.0, -0.5, 0.3, 0.2, 0.0};
  robot->set_arm_command(up);
  run(2.0);
  CHECK_NEAR(-0.5, robot->arm_state().position[1], 0.05);
  robot->set_arm_torque(false);
  robot->set_arm_command(up);
  run(1.0);
  const auto limp = robot->arm_state().position;
  CHECK(std::abs(limp[1] + 0.5) > 0.3);
  robot->set_arm_torque(true);
  run(1.0);
  CHECK_NEAR(limp[1], robot->arm_state().position[1], 0.1);
  robot->set_arm_command(up);
  run(3.0);
  CHECK_NEAR(-0.5, robot->arm_state().position[1], 0.05);

  robot->set_wheel_torque(false);
  const double wheel = robot->left_position();
  robot->set_command(srf_engine::msgs::Twist{{0.1, 0.0, 0.0}, {}});
  run(1.0);
  CHECK_NEAR(wheel, robot->left_position(), 0.05);
  robot->set_wheel_torque(true);
  run(1.0);
  CHECK(robot->left_position() - wheel > 1.0);
}
