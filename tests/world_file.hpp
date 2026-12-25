#pragma once
// data/worlds 의 월드 파일
#include "srf_simulator/config/world_config.hpp"

inline srf_simulator::WorldConfig world_file(const std::string& name) {
  return srf_simulator::WorldConfig::load("package://srf_simulator/worlds/" + name + ".yaml", srf_simulator::with_simulator_package({}));
}
