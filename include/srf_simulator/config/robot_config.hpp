#pragma once
#include "srf_simulator/config/object_config.hpp"

namespace srf_simulator {

// 부품 하나에 속하지 않는 물성. 비우면 1 배 · 늦음 없음
struct RobotPhysics {
  std::optional<double> left_speed_ratio, right_speed_ratio;  // 명령한 바퀴 속도 대비 실제
  std::optional<double> current_ratio;                        // 팔 모터: 읽는 힘 (전류) = 참 힘 × 이 값
  std::optional<double> command_delay, status_delay;          // s: 명령이 모터에 닿기까지, 잰 값이 닿기까지
  bool operator==(const RobotPhysics&) const = default;
};

// 로봇으로서의 설정: 몸은 objects 의 물건이고 (자리 · urdf · link 의 물성), 여기에는 부품 하나에 속하지 않는 것만 둔다.
//   robots: {pak: {object: robot1, drive: {left: {link: wheel_left_link}, right: {link: wheel_right_link}}}}
struct RobotConfig {
  std::string name;                // 앱이 묶는 이름 (pak)
  std::string object;              // 몸: objects 의 이름 ("seat_1/robot1" 처럼 안의 것도). 저절로 찾지 않는다
  std::string left, right;         // drive: 두 바퀴의 link ("" = 로봇 클래스의 것)
  RobotPhysics physics;
  std::vector<std::string> files;  // 물려받은 파일의 이름 (먼 것부터). 물성 파일이 이 이름으로 찾는다
  std::string source;              // 그 가운데 가장 가까운 파일
};

}  // namespace srf_simulator
