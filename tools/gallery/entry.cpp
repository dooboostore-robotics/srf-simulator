#include "gallery/entry.hpp"

#include "srf_simulator/config/object_config.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/hot_air_balloon/hot_air_balloon.hpp"
#include "srf_simulator/objects/solid/solid.hpp"

namespace gallery {

std::unique_ptr<srf_simulator::WorldObject> Entry::make(unsigned seed) const {
  using namespace srf_simulator;
  if (std::string(name) == "hot_air_balloon") return std::make_unique<HotAirBalloon>(0.7, 3.55, seed);
  static const Packages packages = with_simulator_package({});
  static const Generators generators = library_generators();
  const auto config = ObjectConfig::load(packages.at("srf_simulator") + "/objects/" + name + ".yaml", packages);
  return generate(generators, config.generator.value(), seed, name);
}

std::unique_ptr<srf_simulator::World> Entry::world(unsigned seed) const {
  using namespace srf_simulator;
  if (std::string(name) == "hot_air_balloon") {
    auto out = std::make_unique<World>();
    out->add(make(seed), srf_engine::msgs::Pose2D{});
    return out;
  }
  const std::string path = "/tmp/gallery.yaml";  // 글만 넘긴다, 파일은 없다
  const auto packages = with_simulator_package({});
  return std::make_unique<World>(WorldConfig::load(path, packages, {{path, "seed: " + std::to_string(seed) + "\nobjects:\n  " + std::string(name) + ": {extends: package://srf_simulator/objects/" + name + ".yaml, seed: " + std::to_string(seed) + "}\n"}}), World::MakeRobot{}, library_generators());
}

}  // namespace gallery
