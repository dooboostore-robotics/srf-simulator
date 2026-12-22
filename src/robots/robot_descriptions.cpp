#include "srf_simulator/robots/robot_descriptions.hpp"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string_view>

namespace srf_simulator::robots {

std::string robots_directory() { return SRF_SIMULATOR_ROBOTS; }

std::string robot_description(const std::string& relative) {
  std::ifstream file(robots_directory() + "/" + relative);
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}

// shortcut: package:// 를 URDF 폴더 · srf-simulator robots 폴더에서 짐작한다 (App 의 packages 표를 안 쓴다) — RobotMesh · arm_collision · turtlebot3_waffle_pi ·
//   realsense-srf 시뮬 카메라 (urdf_dir) · 앱 main 들이 urdf_dir 을 넘긴다. 시뮬레이터 App 이 app.yaml 의 packages 를 넘기게 바꿀 때 srf_engine::resolve_package_uri 로 바꾼다
std::string resolve_package_path(const std::string& urdf_dir, const std::string& filename) {
  constexpr std::string_view kPackage = "package://";
  constexpr std::string_view kFile = "file://";
  if (filename.rfind(kFile, 0) == 0) return filename.substr(kFile.size());
  if (filename.rfind(kPackage, 0) != 0) return (std::filesystem::path(urdf_dir) / filename).string();
  const std::string rest = filename.substr(kPackage.size());
  const std::size_t slash = rest.find('/');
  const std::string package = rest.substr(0, slash);
  const std::string relative = slash == std::string::npos ? std::string{} : rest.substr(slash + 1);
  const std::filesystem::path package_root = std::filesystem::path(urdf_dir).parent_path();
  if (package_root.filename() == package) return (package_root / relative).string();
  const auto sibling = package_root.parent_path() / package / relative;
  if (std::filesystem::is_regular_file(sibling)) return sibling.string();
  // 앱이 제 폴더에 복사해 고친 URDF 도 순정 부품 메시는 srf-simulator 에서 찾는다
  const std::filesystem::path robots = robots_directory();
  if (std::filesystem::is_regular_file(robots / package / relative)) return (robots / package / relative).string();
  std::error_code error;
  for (const auto& maker : std::filesystem::directory_iterator(robots, error)) {
    if (const auto candidate = maker.path() / package / relative; std::filesystem::is_regular_file(candidate)) return candidate.string();
  }
  return sibling.string();
}

std::string resolve_packages(std::string urdf, const std::string& urdf_dir) {
  for (std::size_t at = urdf.find("package://"); at != std::string::npos; at = urdf.find("package://", at)) {
    const std::size_t end = urdf.find('"', at);
    const std::string path = resolve_package_path(urdf_dir, urdf.substr(at, end - at));
    urdf.replace(at, end - at, path);
    at += path.size();
  }
  return urdf;
}

}  // namespace srf_simulator::robots
