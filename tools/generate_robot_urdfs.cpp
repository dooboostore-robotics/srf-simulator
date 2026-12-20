// 코드로 쌓은 로봇 몸 (진실) 에서 URDF 를 뽑아 data/robots/ 에 쓴다: universal_robots/ur_description/urdf/ur5e.urdf · ur3e.urdf.
//   몸을 바꾼 뒤 다시 돌린다 (덮어쓴다). 뽑은 파일은 서비스로 주는 시작점 — 실제 로봇에 맞춰 쓰는 쪽이 복사해 고친다.
//   사용: srf_simulator_generate_robot_urdfs [data/robots 폴더]
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/robot_builder.hpp"
#include "srf_simulator/robots/universal_robots/ur_arm.hpp"
#include "srf_simulator/robots/urdf_export.hpp"

int main(int argc, char** argv) {
  const std::filesystem::path robots = argc > 1 ? argv[1] : SRF_SIMULATOR_ROBOTS_DIR;
  namespace ur = srf_simulator::robots::universal_robots;
  for (const auto& [name, spec] : {std::pair{"ur5e", ur::UrArmSpec::ur5e()}, std::pair{"ur3e", ur::UrArmSpec::ur3e()}}) {
    srf_simulator::Physics physics;
    std::vector<srf_simulator::robots::GeomVisual> visuals;
    srf_simulator::robots::RobotBuilder builder(physics.spec(), visuals);
    mjsBody* mount = builder.body(physics.world_body(), std::string(name) + "_mount", {0, 0, 0});  // 팔을 바닥에 고정 (뿌리 = base_link)
    ur::build_ur_arm(builder, mount, "", spec, {0, 0, 0});
    physics.changed();
    std::string error;
    if (!physics.compile(error)) {
      std::fprintf(stderr, "%s: MuJoCo 컴파일 실패: %s\n", name, error.c_str());
      return 1;
    }
    const std::string urdf = srf_simulator::robots::export_urdf(physics.model(), std::string(name) + "_mount", name);
    const auto path = robots / "universal_robots/ur_description/urdf" / (std::string(name) + ".urdf");
    std::filesystem::create_directories(path.parent_path());
    std::ofstream(path) << urdf;
    std::printf("[urdf] %s (%zu bytes)\n", path.c_str(), urdf.size());
  }
  return 0;
}
