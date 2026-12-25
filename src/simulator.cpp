#include "srf_engine/util/i18n.hpp"
#include "srf_simulator/simulator.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>
#include <vector>

#include "srf_engine/app.hpp"
#include "srf_engine/context.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_engine/time/time.hpp"

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

struct Simulator::Impl final : SimHost {
  Impl(World& world_value, const SimulatorOptions& options) : world_ref(world_value), recorder(world_value), runner_ref(world_value, options.step_hz) {
    runner_ref.add_listener([this](World& current) {
      for (auto* time_source : time_sources) time_source->set(current.time());  // 로봇마다의 App 시계 = 시뮬레이션 시계
      recorder.record();
    });
  }

  ~Impl() override { runner_ref.stop(); }

  RobotSlot& add(SimulatorRobot& robot, srf_engine::Context& context, srf_engine::App* app) {
    if (robot.world != &world_ref) throw i18n::ErrorOf<std::invalid_argument>("srf-simulator.simulator.put_the_simulatorrobot_into_the");
    if (started) throw i18n::ErrorOf<std::logic_error>("srf-simulator.simulator.call_add_robot_before_start");
    slots.push_back(std::make_unique<RobotSlot>(robot, context, app));
    if (auto* time_source = dynamic_cast<srf_engine::SimulatedTimeSource*>(&context.time_source())) {
      if (std::find(time_sources.begin(), time_sources.end(), time_source) == time_sources.end()) time_sources.push_back(time_source);
    }
    recorder.add_robot(robot, context.name());
    return *slots.back();
  }

  World& world_ref;
  SnapshotRecorder recorder;
  SimulationRunner runner_ref;
  bool started = false;
  std::vector<std::unique_ptr<RobotSlot>> slots;
  std::vector<srf_engine::SimulatedTimeSource*> time_sources;
  std::vector<ISimPlugin*> plugin_list;

  std::vector<ISimPlugin*> plugins() override { return plugin_list; }
  World& world() override { return world_ref; }
  SimulationRunner& runner() override { return runner_ref; }
  std::vector<RobotSlot*> robots() override {
    std::vector<RobotSlot*> out;
    for (auto& slot : slots) out.push_back(slot.get());
    return out;
  }
  void shutdown_plugins() {
    for (auto it = plugin_list.rbegin(); it != plugin_list.rend(); ++it) (*it)->shutdown();
  }
};

Simulator::Simulator(World& world, SimulatorOptions options) : impl_(std::make_unique<Impl>(world, options)) {}

Simulator::Simulator(srf_engine::Context& context, World& world, SimulatorRobot& robot, SimulatorOptions options)
    : impl_(std::make_unique<Impl>(world, options)) {
  impl_->add(robot, context, nullptr);
}

Simulator::~Simulator() {
  stop();
  if (impl_) impl_->shutdown_plugins();
}

RobotSlot& Simulator::add_robot(SimulatorRobot& robot, srf_engine::App& app) { return impl_->add(robot, app.context(), &app); }

std::vector<RobotSlot*> Simulator::robots() { return impl_->robots(); }

SimHost& Simulator::host() { return *impl_; }

void Simulator::add_plugin(ISimPlugin& plugin, RobotSlot& robot) {
  impl_->plugin_list.push_back(&plugin);
  plugin.initialize(*impl_, robot);
}

void Simulator::add_plugin(ISimPlugin& plugin) {
  if (impl_->slots.empty()) throw i18n::ErrorOf<std::logic_error>("srf-simulator.simulator.add_plugin_no_robot_add");
  add_plugin(plugin, *impl_->slots.front());
}

void Simulator::start() {
  if (impl_->started) {
    return;
  }
  impl_->started = true;
  impl_->runner_ref.start();
}

void Simulator::stop() {
  if (!impl_ || !impl_->started) {
    return;
  }
  impl_->started = false;
  impl_->runner_ref.stop();
}

World& Simulator::world() { return impl_->world_ref; }
SimulatorRobot& Simulator::robot() {
  if (impl_->slots.empty()) throw i18n::ErrorOf<std::logic_error>("srf-simulator.simulator.simulator_robot_no_robot");
  return impl_->slots.front()->robot();
}
SimulationRunner& Simulator::runner() { return impl_->runner_ref; }
SnapshotStore& Simulator::snapshots() { return impl_->recorder.store(); }
const SnapshotStore& Simulator::snapshots() const { return impl_->recorder.store(); }

}  // namespace srf_simulator
