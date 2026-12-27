#pragma once
#include "srf_simulator/config/robot_config.hpp"

namespace srf_simulator {

// 어떻게 움직이나: 트윈이 잰 값. 월드 파일의 값을 덮는다
struct PhysicsConfig {
  std::string path;                              // 읽은 파일
  SurfacePhysics ground;
  std::map<std::string, ObjectPhysics> objects;  // 물건 파일의 이름 (물려받은 것 모두) 또는 월드의 물건 이름

  std::map<std::string, LinkConfigs> links;      // 물건 파일 이름 (또는 물건 이름) → URDF link 마다의 값 (파일에서는 그 물건의 objects)
  // 로봇 파일의 이름 (물려받은 것 모두) 또는 robots 의 이름. 파일에서는 한 칸에 같이 적는다
  std::map<std::string, RobotPhysics> robots;
  std::map<std::string, LinkConfigs> robot_links;

  static PhysicsConfig load(const std::string& path, const Paths& paths, const Texts& texts = {});
  void save(const std::string& path, const std::string& header = {}) const;
  void save_changes(const std::string& path, const std::string& base, const Paths& paths) const;
};

}  // namespace srf_simulator
