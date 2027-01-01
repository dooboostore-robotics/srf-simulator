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
#include <mujoco/mujoco.h>

#include "srf_simulator/physics.hpp"
#include "srf_simulator/config/object_config.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/render/textures.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/simulator.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/robots/flying_robot.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/time/simulated_time_source.hpp"

#include "test_framework.hpp"
#include "world_file.hpp"

namespace {

srf_simulator::RobotConfig library_robot(const std::string& name) { return srf_simulator::RobotConfig::load("package://srf_simulator/robots/" + name + ".yaml", srf_simulator::with_simulator_package({})); }

class Bridge final : public srf_engine::Node {
 public:
  Bridge(srf_engine::Context& context, srf_simulator::robots::WheeledRobot& robot)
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
  srf_simulator::robots::WheeledRobot& robot_;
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
  srf_simulator::World world(world_file("maze"));
  auto robot_holder = std::make_unique<srf_simulator::robots::WheeledRobot>(library_robot("turtlebot3_waffle_pi"));
  // (0.28, 0)의 노란 graspable 퍽을 피해 (0, 0.5)에서 +x로 출발한다.
  auto* actual = static_cast<srf_simulator::robots::WheeledRobot*>(
      world.add(std::move(robot_holder), srf_engine::msgs::Pose2D{0.0, 0.5, 0.0}));
  world.step(0.002);  // 첫 걸음에 물리 모델이 만들어진다
  const double ahead = world.ray_distance(0.0, 0.5, 0.0);
  CHECK(std::isfinite(ahead));
  CHECK(ahead > 0.5);
  CHECK(ahead < 2.3);
  actual->set_command(srf_engine::msgs::Twist{{0.2, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 120; ++i) {
    world.step(1.0 / 60.0);  // 2초
  }
  CHECK_NEAR(0.4, actual->pose.x, 0.03);  // 바퀴가 빨라지는 동안 조금 늦는다
  CHECK_NEAR(0.5, actual->pose.y, 0.02);
  CHECK_NEAR(0.0, actual->pose.theta, 0.02);
}

SRF_TEST(simulation_publishes_scan_imu_odom_and_filtered) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);

  srf_simulator::World world(world_file("maze"));
  auto robot_holder = std::make_unique<srf_simulator::robots::WheeledRobot>(library_robot("turtlebot3_waffle_pi"), true, 7);
  auto* robot = static_cast<srf_simulator::robots::WheeledRobot*>(world.add(std::move(robot_holder)));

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
  auto* drone = static_cast<srf_simulator::robots::FlyingRobot*>(world.add(std::make_unique<srf_simulator::robots::FlyingRobot>(library_robot("drone"))));
  std::optional<srf_engine::msgs::Odometry> odom;
  drone->set_odom_callback([&](const srf_engine::msgs::Odometry& m) { odom = m; });
  for (int i = 0; i < 200; ++i) world.step(0.01);  // 2 s: 뜬다
  CHECK_NEAR(0.3, drone->z, 1e-6);
  CHECK_NEAR(0.0, drone->pose.x, 1e-9);
  drone->set_command({{0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 600; ++i) world.step(0.01);  // 6 s 를 앞으로: 턱은 넘고 벽 앞에서 선다
  CHECK_NEAR(1.55 - drone->radius, drone->pose.x, 1e-3);
  CHECK(odom.has_value());
  if (odom) {
    CHECK_NEAR(0.3, odom->pose.pose.position.z, 1e-6);
    CHECK(odom->pose.pose.position.x > 1.5);  // 추정은 명령대로 쌓인다 (벽에 막힌 것을 모른다)
  }
  drone->set_command({{0.0, 0.0, 0.2}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 100; ++i) world.step(0.01);  // 1 s 를 0.2 m/s 로 오른다
  CHECK_NEAR(0.5, drone->z, 1e-3);
}

SRF_TEST(drone_stops_at_the_solids_of_a_world_file) {
  srf_simulator::World world;
  world.enable_physics();
  const auto wall = [&](double x, double z0, double height, double yaw) { world.add(std::make_unique<srf_simulator::Solid>(std::vector{srf_simulator::box(0, 0, 0.05, 1.0, z0, height, {1, 1, 1})}, 0.0), srf_engine::msgs::Pose2D{x, 0.0, yaw}); };
  wall(0.6, 0.0, 0.10, 0.0);  // 낮은 턱은 넘고
  wall(0.9, 1.0, 1.0, 0.0);   // 머리 위의 것은 밑으로 지나고
  wall(1.6, 0.0, 1.0, M_PI);  // 높은 벽에는 막힌다
  auto* drone = static_cast<srf_simulator::robots::FlyingRobot*>(world.add(std::make_unique<srf_simulator::robots::FlyingRobot>(library_robot("drone"))));
  for (int i = 0; i < 200; ++i) world.step(0.01);
  drone->set_command({{0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  for (int i = 0; i < 600; ++i) world.step(0.01);
  CHECK_NEAR(1.55 - drone->radius, drone->pose.x, 1e-3);
  CHECK_NEAR(0.0, drone->pose.y, 1e-3);
}

SRF_TEST(turtlebot3_manipulation_arm_follows_targets_without_physics) {
  srf_simulator::World world;  // 물리 없는 월드: 바닥은 기구학, 팔은 명령한 곳에 그대로 (수동은 1.2 rad/s 로 따라간다)
  auto* robot = static_cast<srf_simulator::robots::ArmRobot*>(
      world.add(std::make_unique<srf_simulator::robots::ArmRobot>(library_robot("turtlebot3_manipulation")), srf_engine::msgs::Pose2D{1.0, 2.0, 0.0}));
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
  auto* robot = static_cast<srf_simulator::robots::ArmRobot*>(
      world.add(std::make_unique<srf_simulator::robots::ArmRobot>(library_robot("turtlebot3_manipulation")), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0}));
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

// 바퀴가 없는 로봇: 받침이 바닥에 고정되고 여섯 관절이 목표로 간다
SRF_TEST(robot_file_alone_makes_a_fixed_arm) {
  for (const std::string name : {"ur5e", "ur3e"}) {
    srf_simulator::World world;
    world.enable_physics();
    auto* arm = static_cast<srf_simulator::robots::ArmRobot*>(world.add(std::make_unique<srf_simulator::robots::ArmRobot>(library_robot(name)), srf_engine::msgs::Pose2D{1.0, 0.0, 0.0}));
    arm->set_manual_arm(false);
    arm->set_arm_command({0.5, -1.2, 1.0, 0.3, 0.2, 0.1});
    for (int i = 0; i < 1500; ++i) world.step(0.002);
    const auto q = arm->arm_state().position;
    CHECK_EQ(std::size_t{6}, q.size());
    const double goal[] = {0.5, -1.2, 1.0, 0.3, 0.2, 0.1};
    for (std::size_t i = 0; i < q.size(); ++i) CHECK_NEAR(goal[i], q[i], 0.03);
    CHECK_NEAR(1.0, arm->pose.x, 1e-6);
    CHECK(arm->tcp_world()[2] > 0.2);
  }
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
  srf_simulator::World world(world_file("maze"));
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
  srf_simulator::World world(world_file("maze"));
  auto robot_holder = std::make_unique<srf_simulator::robots::WheeledRobot>(library_robot("turtlebot3_waffle_pi"), false, 42);
  auto* robot = static_cast<srf_simulator::robots::WheeledRobot*>(world.add(std::move(robot_holder)));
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
  const Paths paths = with_simulator_package({});
  const auto from_file = [&](const std::string& name) { return ObjectConfig::load(paths.packages.at("srf_simulator") + "/objects/" + name + ".yaml", paths); };
  const Solid can(from_file("coca_cola_can"));
  const Solid crushed(from_file("coca_cola_can_crushed"));
  const Solid bottle(from_file("pokemon_soda_bottle")), bare(from_file("pokemon_soda_bottle_bare")), carton(from_file("emong_carton_matcha_crushed")), wall(from_file("acrylic_wall"));
  const Solid pillar(from_file("striped_pillar"));  // 줄무늬 기둥 (원기둥 · 윗뚜껑 · 받침 판)
  for (const Solid* object : std::initializer_list<const Solid*>{&can, &crushed, &bottle, &bare, &carton, &wall, &pillar}) {
    const double top = depth_at_center(*object, object->height + 0.3, object->height / 2);
    const double bottom = depth_at_center(*object, -0.3, object->height / 2);
    CHECK_NEAR(top, 0.3, 0.007);  // 캔 뚜껑 판은 이음 테보다 약 6 mm 들어갔다 (countersink)
    CHECK(bottom > 0.29 && bottom < 0.31);  // 캔 · PET 바닥은 가운데가 5 mm 까지 들어갔다
  }
}

// 광선: 벽돌 방에서 남쪽 벽 (y −1.5) 과 북쪽 칸막이 (x 1.5, y 0.8) 가 닿는 거리 — 물리 형상이 자리에 맞게 놓였다
SRF_TEST(brick_room_ray_hits_wall_and_partition) {
  using namespace srf_simulator;
  World room(world_file("brick-room"));
  room.step(0.01);
  const RaySnapshot rays(*room.physics());
  const std::array<unsigned char, 6> groups{1, 0, 1, 0, 0, 0};  // 환경 · 낮은 턱
  CHECK_NEAR(1.5, rays.ray({1.5, 0.0, 0.2}, {0.0, -1.0, 0.0}, groups), 0.02);
  CHECK_NEAR(0.8, rays.ray({1.5, 0.0, 0.2}, {0.0, 1.0, 0.0}, groups), 0.03);
  CHECK(std::isinf(rays.ray({1.5, 0.0, 0.2}, {0.0, 1.0, 0.0}, {0, 0, 0, 0, 0, 0})));  // 본 그룹이 없으면 아무것도 안 맞는다
}

// 물결치는 벽: 광선 (라이다) 은 보이는 물결 면에 맞고, 부딪히는 몸은 곧은 상자 그대로다
SRF_TEST(lidar_sees_the_waves_of_a_wall_but_things_touch_a_flat_box) {
  using namespace srf_simulator;
  World office(world_file("office"));
  office.step(0.01);
  const RaySnapshot rays(*office.physics());
  double seen[2]{10.0, 0.0}, touched[2]{10.0, 0.0};
  for (double x = 1.0; x < 5.0; x += 0.05) {  // 남쪽 바깥벽 (y −1), 사무실 안에서. 허리 띠판 위
    const double lidar = rays.ray({x, 0.0, 2.2}, {0, -1, 0}, {1, 0, 1, 1, 0, 0}), body = rays.ray({x, 0.0, 2.2}, {0, -1, 0}, {0, 0, 0, 1, 0, 0});
    seen[0] = std::min(seen[0], lidar), seen[1] = std::max(seen[1], lidar), touched[0] = std::min(touched[0], body), touched[1] = std::max(touched[1], body);
  }
  std::printf("  라이다 %.4f – %.4f m, 몸 %.4f – %.4f m\n", seen[0], seen[1], touched[0], touched[1]);
  CHECK(seen[1] - seen[0] > 0.001 && seen[1] - seen[0] < 0.012);
  CHECK(touched[1] - touched[0] < 0.001);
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
  auto* robot = static_cast<srf_simulator::robots::ArmRobot*>(
      world.add(std::make_unique<srf_simulator::robots::ArmRobot>(library_robot("turtlebot3_manipulation")), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0}));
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

  robot->set_arm_joint_torque(2, false);  // 팔꿈치만
  run(1.0);
  const double elbow = robot->arm_state().position[2];
  CHECK(std::abs(elbow - up[2]) > 0.2);
  CHECK_NEAR(-0.5, robot->arm_state().position[1], 0.1);
  robot->set_arm_joint_torque(2, true);
  run(1.0);
  CHECK_NEAR(elbow, robot->arm_state().position[2], 0.1);

  robot->set_wheel_torque(false);
  const double wheel = robot->left_position();
  robot->set_command(srf_engine::msgs::Twist{{0.1, 0.0, 0.0}, {}});
  run(1.0);
  CHECK_NEAR(wheel, robot->left_position(), 0.05);
  robot->set_wheel_torque(true);
  run(1.0);
  CHECK(robot->left_position() - wheel > 1.0);
}

SRF_TEST(a_robot_can_be_moved_and_tilted_by_hand) {
  srf_simulator::World world;
  world.enable_physics();
  auto* robot = static_cast<srf_simulator::robots::WheeledRobot*>(world.add(std::make_unique<srf_simulator::robots::WheeledRobot>(library_robot("turtlebot3_waffle_pi"))));
  srf_engine::msgs::LaserScan scan;
  srf_engine::msgs::Imu imu;
  robot->set_scan_callback([&](const auto& m) { scan = m; });
  robot->set_imu_callback([&](const auto& m) { imu = m; });
  const auto run = [&](double seconds) { for (int i = 0; i < static_cast<int>(seconds * 100.0); ++i) world.step(0.01); };
  run(0.5);
  robot->move_to({1.0, -2.0, 0.5}, 0.0);
  run(0.5);
  CHECK_NEAR(1.0, robot->pose.x, 0.01);
  CHECK_NEAR(-2.0, robot->pose.y, 0.01);
  CHECK_NEAR(0.5, robot->pose.theta, 0.02);
  CHECK(!std::isfinite(scan.ranges[0]) || scan.ranges[0] > 3.0F);  // 빈 바닥 위에 바로 서 있다
  CHECK_NEAR(9.81, imu.linear_acceleration.z, 0.05);

  constexpr double kLean = 0.35;  // rad, 앞으로 숙인다
  robot->hold(srf_simulator::ObjectPose{1.0, -2.0, 0.0, 0.0, kLean, 0.5});
  run(0.5);
  CHECK_NEAR(kLean, robot->base_tilt()[1], 0.02);
  CHECK_NEAR(-9.81 * std::sin(kLean), imu.linear_acceleration.x, 0.2);
  CHECK_NEAR(0.0, imu.linear_acceleration.y, 0.1);
  const double height = scan.ranges[0] * std::sin(kLean);  // 앞 광선이 바닥에 닿았다
  CHECK(height > 0.08 && height < 0.2);
  CHECK(!std::isfinite(scan.ranges[180]));  // 뒤는 하늘
  CHECK_NEAR(1.0, robot->pose.x, 0.01);

  robot->hold(std::nullopt);
  run(1.5);
  CHECK_NEAR(0.0, robot->base_tilt()[1], 0.03);  // 놓으면 바퀴로 내려선다
}

SRF_TEST(the_lidar_sees_other_robots) {
  srf_simulator::World world;
  world.enable_physics();
  const auto add = [&] { return static_cast<srf_simulator::robots::WheeledRobot*>(world.add(std::make_unique<srf_simulator::robots::WheeledRobot>(library_robot("turtlebot3_waffle_pi")))); };
  auto* robot = add();
  srf_engine::msgs::LaserScan scan;
  robot->set_scan_callback([&](const auto& m) { scan = m; });
  const auto run = [&](double seconds) { for (int i = 0; i < static_cast<int>(seconds * 100.0); ++i) world.step(0.01); };
  run(0.5);
  for (const float range : scan.ranges) CHECK(!std::isfinite(range));  // 혼자면 아무것도 없다: 라이다가 맨 위에 있고 제 통은 지나친다

  auto* other = add();
  other->move_to({1.5, 0.0, 0.0}, 0.0);  // 앞 1.5 m 에 등을 보이고 섰다
  run(0.5);
  CHECK(scan.ranges[0] > 1.1F && scan.ranges[0] < 1.6F);
  CHECK(!std::isfinite(scan.ranges[90]) && !std::isfinite(scan.ranges[180]) && !std::isfinite(scan.ranges[270]));
}

// 상판에 기둥 둘: 라이다 앞 20 cm · 옆 8 cm
class MastRobot final : public srf_simulator::robots::WheeledRobot {
 public:
  using WheeledRobot::WheeledRobot;

 protected:
  void prepare_body(mjSpec* robot) override {
    for (const auto& [x, y] : {std::pair{0.20, 0.0}, std::pair{0.0, 0.08}}) {
      auto* mast = mjs_addGeom(mjs_findBody(robot, "base_link"), nullptr);
      mast->type = mjGEOM_BOX, mast->group = srf_simulator::kRobotGroup, mast->contype = mast->conaffinity = 0, mast->mass = mast->density = 0.0;
      mast->size[0] = mast->size[1] = 0.02, mast->size[2] = 0.05;
      mast->pos[0] = -0.064 + x, mast->pos[1] = y, mast->pos[2] = 0.122;  // base_scan 에서
    }
  }
};

SRF_TEST(the_lidar_sees_its_own_body_where_that_is_in_the_way) {
  srf_simulator::World world;
  world.enable_physics();
  auto config = library_robot("turtlebot3_waffle_pi");
  config.lidar->min_range = 0.12;
  auto* robot = static_cast<srf_simulator::robots::WheeledRobot*>(world.add(std::make_unique<MastRobot>(config)));
  srf_engine::msgs::LaserScan scan;
  robot->set_scan_callback([&](const auto& m) { scan = m; });
  const auto run = [&](double seconds) { for (int i = 0; i < static_cast<int>(seconds * 100.0); ++i) world.step(0.01); };
  run(0.5);
  CHECK_NEAR(0.18, scan.ranges[0], 0.01);       // 앞 20 cm 의 기둥 (두께 4 cm) 에 맞는다
  CHECK(!std::isfinite(scan.ranges[90]));       // 옆 8 cm 의 기둥: 너무 가까워 못 재고, 그 뒤도 안 보인다
  CHECK(!std::isfinite(scan.ranges[180]));      // 뒤는 비었다
  CHECK_NEAR(0.18, robot->state().scan_ranges[0], 0.01);  // 화면에 그리는 점도 같다
}
