#pragma once
// srf-simulator 가 주는 로봇의 몸 설명 (URDF · SRDF · 메시): data/robots/<제조사>/<ROS 패키지>/ — 예: robotis/turtlebot3_description.
//   앱이 센서를 더 단 로봇은 이 URDF 를 제 폴더에 복사해 고친다 (package:// 순정 부품 메시는 그대로 여기서 찾는다 — render::resolve_mesh_path)
#include <map>
#include <string>

namespace srf_simulator::robots {

[[nodiscard]] std::string robots_directory();  // data/robots 의 절대 경로
// robots_directory() + "/" + relative 의 글 (못 읽으면 빈 문자열). 예: robot_description("robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf")
[[nodiscard]] std::string robot_description(const std::string& relative);
// URDF 안의 경로 (package://<패키지>/… · file://… · 상대 경로) → 파일 경로. <패키지> 는 차례로: packages (app.yaml 의 packages) · URDF 가 든 패키지 (<패키지>/urdf/) ·
//   srf-simulator 가 주는 로봇의 패키지. 셋 다 아니면 그 이름을 말하고 멈춘다 (i18n::Error)
[[nodiscard]] std::string resolve_package_path(const std::string& urdf_dir, const std::string& filename, const std::map<std::string, std::string>& packages = {});
// URDF 글의 package:// 를 모두 파일 경로로 바꾼다 (MuJoCo 가 메시를 읽게)
[[nodiscard]] std::string resolve_packages(std::string urdf, const std::string& urdf_dir, const std::map<std::string, std::string>& packages = {});

}  // namespace srf_simulator::robots
