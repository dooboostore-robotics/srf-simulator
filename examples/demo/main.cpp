#include <QApplication>
#include <QTimer>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "srf_engine/util/args.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_localization/nodes/diff_drive_odometry_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/simulator.hpp"
#include "srf_simulator/simulator_window.hpp"
#include "srf_engine/time/time.hpp"
#include "srf_viz/qt/viz_window.hpp"

// 데모 앱 로컬 ROS 접착제 (코어/에셋 라이브러리에 넣지 않는다).
#include "map_publisher_node.hpp"
#include "robot_bridge_node.hpp"

#ifndef SRF_SIMULATOR_URDF
#define SRF_SIMULATOR_URDF "data/turtlebot.urdf"
#endif

namespace {

std::string read_text(const std::string& path) {
  std::ifstream stream(path);
  if (!stream) {
    return {};
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

std::vector<bool> ekf_config(std::initializer_list<int> enabled) {
  std::vector<bool> config(15, false);
  for (const int index : enabled) {
    if (index >= 0 && index < 15) {
      config[static_cast<std::size_t>(index)] = true;
    }
  }
  return config;
}

// 라이다 높이에서 보이는 붙박이 상자 = 지도의 벽
std::vector<srf_simulator::Wall> walls_of(const srf_simulator::Physics& physics, double height = 0.132) {
  const mjModel* m = physics.model();
  const mjData* d = physics.data();
  std::vector<srf_simulator::Wall> out;
  for (int g = 0; g < m->ngeom; ++g) {
    const mjtNum *size = m->geom_size + 3 * g, *at = d->geom_xpos + 3 * g, *turn = d->geom_xmat + 9 * g;
    if (m->geom_type[g] != mjGEOM_BOX || m->body_weldid[m->geom_bodyid[g]] != 0 || at[2] - size[2] > height || at[2] + size[2] < height) continue;
    out.push_back({.center_x = at[0], .center_y = at[1], .half_x = size[0], .half_y = size[1], .height = at[2] + size[2], .yaw = std::atan2(turn[3], turn[0])});
  }
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  QApplication application(argc, argv);

  const srf_engine::Args args(argc, argv);
  if (args.help()) {
    std::cout << "usage: srf_simulator [--screenshot PATH] [--screenshot-sim PATH]\n"
                 "                       [--duration SEC] [--headless] [--no-noise]\n"
                 "                       [--seed N] [--zoom DIST] [--port PORT]\n";
    return 0;
  }
  const bool headless = args.flag("--headless");
  const bool noisy = !args.flag("--no-noise");
  const std::uint32_t seed = args.get("--seed", std::uint32_t{42});
  double duration = args.get("--duration", 0.0);
  const double zoom = args.get("--zoom", 0.0);
  const int peer_port = args.get("--port", 0);
  const std::string screenshot = args.get("--screenshot", "");
  const std::string screenshot_sim = args.get("--screenshot-sim", "");
  if (duration <= 0.0) {
    duration = (screenshot.empty() && screenshot_sim.empty() && !headless) ? -1.0 : 4.0;
  }

  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  options.name = "srf_simulator";
  if (peer_port > 0) {
    options.network.security = false;  // 시뮬레이터 구경용: 누구나 붙는다
    options.network.name = "srf_simulator";
    options.network.host = "0.0.0.0";
    options.network.port = static_cast<std::uint16_t>(peer_port);
  }
  srf_engine::App app(nullptr, options);
  if (const auto* peer = app.context().peer_network()) {
    std::printf("[srf] peer listen: 0.0.0.0:%d\n", static_cast<int>(peer->port()));
  }

  auto config = srf_simulator::WorldConfig::load("package://srf_simulator/worlds/maze.yaml", srf_simulator::with_simulator_package({}));
  config.seed = srf_simulator::Seed{seed, false};
  auto world = std::make_unique<srf_simulator::World>(config);
  const auto drive = srf_simulator::RobotConfig::load("package://srf_simulator/robots/turtlebot3_waffle_pi_robot.yaml", srf_simulator::with_simulator_package({}));
  auto robot_holder = std::make_unique<srf_simulator::robots::WheeledRobot>(drive, SRF_SIMULATOR_URDF, noisy, seed);
  auto* robot = static_cast<srf_simulator::robots::WheeledRobot*>(
      world->add(std::move(robot_holder)));

  const std::string urdf = read_text(SRF_SIMULATOR_URDF);
  if (urdf.empty()) {
    std::cerr << "cannot read the URDF: " << SRF_SIMULATOR_URDF << "\n";
    return 1;
  }
  world->step(0.002);  // 첫 걸음에 물리 모델을 만든다
  srf_simulator::MapPublisherNode map_publisher(app.context(), walls_of(*world->physics()));
  srf_simulator::RobotBridgeNode bridge(app.context(), *robot);
  srf_tf::RobotStatePublisherNode robot_state(
      app.context(), "robot_state_publisher",
      std::map<std::string, srf_engine::ParamValue>{{"robot_description", urdf}});
  srf_localization::DiffDriveOdometryNode odometry(
      app.context(), "diff_drive_odometry",
      std::map<std::string, srf_engine::ParamValue>{
          {"publish_tf", false},
          {"wheel_radius", drive.drive->wheel_radius},
          {"wheel_separation", drive.drive->wheel_separation}});
  srf_localization::EkfNode ekf(
      app.context(), "ekf_filter_node",
      std::map<std::string, srf_engine::ParamValue>{
          {"odom0", std::string("odom")},
          {"odom0_config", ekf_config({6, 11})},
          {"imu0", std::string("imu")},
          {"imu0_config", ekf_config({11})},
          {"publish_tf", true}});

  srf_simulator::Simulator simulator(app.context(), *world, *robot);
  srf_simulator::SimulatorWindow sim_window({}, simulator.snapshots(), bridge);
  srf_viz::qt::VizWindow window(app.context());
  window.set_fixed_frame("map");
  if (zoom > 0.0) {
    window.scene().set_camera_distance(zoom);
    sim_window.view().set_camera_distance(zoom);
  }
  sim_window.resize(740, 860);
  sim_window.move(20, 20);
  window.resize(1100, 860);
  window.move(780, 20);
  sim_window.show();
  window.show();
  bridge.logger().info("Simulator: noisy=%s, objects=%zu, nodes=%zu",
                       noisy ? "true" : "false", world->objects().size(),
                       app.context().node_names().size());

  const auto send_twist = [&bridge](double linear, double angular) {
    bridge.publish("cmd_vel",
                   srf_engine::msgs::Twist{{linear, 0.0, 0.0}, {0.0, 0.0, angular}},
                   srf_engine::QOS_COMMAND);
  };
  if (screenshot.empty() && duration <= 0.0) {
    send_twist(0.0, 0.0);
  } else {
    send_twist(0.16, 0.28);
  }
  simulator.start();

  if (!screenshot.empty() || !screenshot_sim.empty()) {
    for (const auto& path_text : {screenshot, screenshot_sim}) {
      if (!path_text.empty()) {
        const std::filesystem::path path(path_text);
        if (path.has_parent_path()) {
          std::filesystem::create_directories(path.parent_path());
        }
      }
    }
    QTimer::singleShot(static_cast<int>(duration * 1000.0), &window, [&] {
      bool saved = true;
      if (!screenshot.empty()) {
        const bool ok = window.save_screenshot(QString::fromStdString(screenshot));
        std::cout << (ok ? "screenshot saved: " : "screenshot failed: ") << screenshot << "\n";
        saved = saved && ok;
      }
      if (!screenshot_sim.empty()) {
        const bool ok = sim_window.save_screenshot(QString::fromStdString(screenshot_sim));
        std::cout << (ok ? "sim screenshot saved: " : "sim screenshot failed: ")
                  << screenshot_sim << "\n";
        saved = saved && ok;
      }
      application.exit(saved ? 0 : 2);
    });
  } else if (duration > 0.0) {
    QTimer::singleShot(static_cast<int>(duration * 1000.0), &application,
                       [&] { application.quit(); });
  }

  const int result = application.exec();
  simulator.stop();
  return result;
}
