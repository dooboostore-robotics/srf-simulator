#pragma once
// URDF ↔ 우리 물건 (편집기에서 고칠 수 있는 물건 파일). 관절의 말 (type · axis · limit · 원점) 은 둘이 같다.
//   URDF 를 그대로 놓는 것 (물건의 urdf 칸) 과 달리, link 마다 안의 물건 하나 · joint 마다 관절 하나로 풀어 모양 · 충돌 · 축을 고친다.
#include <map>
#include <string>
#include <vector>

#include "srf_simulator/config/object_config.hpp"

namespace srf_simulator::robots {

struct UrdfConversion {
  std::string file;                // 만든 파일
  std::vector<std::string> notes;  // 그대로 옮기지 못한 것 (사람에게 보일 글)
};

[[nodiscard]] bool is_urdf(const std::string& path);
// <folder>/<이름>/<이름>.yaml 과 그 옆의 메시 (.obj). 같은 이름이 있으면 이름_2 …. 못 읽으면 std::runtime_error, 만들다 만 폴더는 남기지 않는다
//   무게 없는 고정 link 는 부모와 한 물건이 되고, 메시로 된 collision 은 상자 · 원기둥 · 공으로 맞춘다. 뿌리 이름이 world 면 고정 물건
UrdfConversion import_urdf(const std::string& urdf, const std::string& folder, const Packages& packages);
// <folder>/<이름>_description/: ROS 2 패키지 하나 (package.xml · urdf/<이름>.urdf · meshes/). 이미 있으면 덮어쓴다
UrdfConversion export_urdf(const ObjectConfig& object, const std::string& folder);

}  // namespace srf_simulator::robots
