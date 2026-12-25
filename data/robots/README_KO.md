[English](README.md) · 한국어

# 로봇 설명

srf-simulator 가 주는 로봇들의 설명 (URDF, SRDF, 메시) 이다. 만든 회사 아래 폴더마다 ROS 식 패키지 하나다:

| 패키지 | 로봇 | 코드 |
|---|---|---|
| `robotis/turtlebot3_description` | ROBOTIS TurtleBot3 Waffle Pi (LDS-01, Pi 카메라) | `srf_simulator::robots::robotis::TurtleBot3WafflePi` |
| `robotis/open_manipulator_x_description` | ROBOTIS OpenMANIPULATOR-X (관절 4 개 + 그리퍼), 뿌리 링크 `link1` | `srf_simulator::robots::robotis::OpenManipulatorX` |
| `robotis/turtlebot3_manipulation_description` | Waffle Pi + OpenMANIPULATOR-X (`base_fixed`: base_link → link1 이 −0.092 0 0.091, LDS 는 x −0.024 로 옮긴다), 자기 충돌용 SRDF | `srf_simulator::robots::robotis::TurtleBot3Manipulation` |
| `universal_robots/ur_description` | UR5e, UR3e, 팔만 (코드로 쌓은 몸에서 `tools/generate_robot_urdfs.cpp` 가 뽑는다, CMake 타깃 `srf_simulator_generate_robot_urdfs`) | `srf_simulator::robots::universal_robots::build_ur_arm` |
| `drone_description` | srf 의 간단한 드론 | `srf_simulator::robots::Drone` |

이 파일들은 **편의로 주는 출발점** 이다. 시뮬레이터는 이것이 진짜 로봇과 맞는다고 말하지 않는다.
앱은 출발점으로 삼은 것을 자기 폴더에 복사해 자기 로봇에 맞게 고친다 (센서, 브래킷, 한계).
원래 있던 `package://` 메시는 복사본에서도 여기 것을 찾아 쓴다 (`srf_simulator::robots::resolve_package_path`).

시험 `robot_descriptions_compose_the_parts` (`tests/test_sim.cpp`) 는 합친 파일이 두 부품 파일의 관절을 그대로 갖는지만 본다. 진짜 로봇과 견주지는 않는다.

## 라이선스

- `robotis/*`: URDF 와 메시는 ROBOTIS 의 것 (turtlebot3, turtlebot3_manipulation, open_manipulator), Apache License 2.0 — https://github.com/ROBOTIS-GIT
- `universal_robots/*`: srf-simulator 가 공개된 치수로 만든 것 (Universal Robots 의 메시는 없다), 이 저장소의 나머지와 같은 MIT
