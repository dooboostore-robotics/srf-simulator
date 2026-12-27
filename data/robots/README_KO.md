[English](README.md) · 한국어

# 로봇 설명

srf-simulator 가 주는 로봇들이다. `<이름>.yaml` 하나가 로봇 하나다: URDF 와, URDF 에 없는 것 (바퀴, 모터, 센서, 팔, link 의 마찰). 칸은 [설정 파일](../../docs/config_KO.md) 에 있다. 설명 (URDF, SRDF, 메시) 은 만든 회사 아래 폴더마다 ROS 식 패키지 하나다:

| 패키지 | 로봇 | 파일 |
|---|---|---|
| `robotis/turtlebot3_description` | ROBOTIS TurtleBot3 Waffle Pi (LDS-01, Pi 카메라) | `turtlebot3_waffle_pi.yaml` |
| `robotis/open_manipulator_x_description` | ROBOTIS OpenMANIPULATOR-X (관절 4 개 + 그리퍼), 뿌리 링크 `link1` | — |
| `robotis/turtlebot3_manipulation_description` | Waffle Pi + OpenMANIPULATOR-X (`base_fixed`: base_link → link1 이 −0.092 0 0.091, LDS 는 x −0.024 로 옮긴다), 자기 충돌용 SRDF | `turtlebot3_manipulation.yaml` |
| `universal_robots/ur_description` | UR5e, UR3e, 팔만 | `ur5e.yaml`, `ur3e.yaml` (UR3e 의 모터 게인은 어림) |
| `boston_dynamics/spot_description` | Boston Dynamics Spot, 팔이 없는 것과 있는 것 | `spot.yaml`, `spot_arm.yaml` |
| `boston_dynamics/atlas_description` | Boston Dynamics 전기 아틀라스를 닮은 모델 (관절 56, 1.9 m, 90 kg) | `atlas.yaml` (모터의 값은 모두 어림) |
| `unitree/go2_description`, `unitree/g1_description`, `unitree/h1_description` | Unitree Go2 (네 다리), G1 · H1 (휴먼노이드) | `go2.yaml`, `g1.yaml`, `h1.yaml` (Go2 와 H1 의 모터 게인은 어림) |
| `pollen_robotics/microduck_description` | Pollen Robotics Microduck, 작은 두 다리 로봇 (게인은 어림). **메시는 비상업용** | `microduck.yaml` |
| `franka/panda_description` | Franka Emika Panda 와 손 | `panda.yaml` |
| `the_robot_studio/so101_description` | SO-101 (LeRobot) | `so101.yaml` |
| `enactic/openarm_description` | Enactic OpenArm, 받침대 위의 두 팔과 두 손 | `openarm.yaml` |
| `bitcraze/crazyflie_description`, `skydio/x2_description` | Crazyflie 2, Skydio X2 | `crazyflie.yaml`, `skydio_x2.yaml` |
| `drone_description` | srf 의 간단한 드론 | `drone.yaml` |

다리로 서는 로봇 (`legs`) 은 온몸의 관절을 지키며 스스로 선다. 밀면 흔들리고 세게 밀면 넘어진다. 걷기는 들어 있지 않다: 앱이 관절을 보낸다.

이 파일들은 **편의로 주는 출발점** 이다. 시뮬레이터는 이것이 진짜 로봇과 맞는다고 말하지 않는다.
앱은 출발점으로 삼은 것을 자기 폴더에 복사해 자기 로봇에 맞게 고친다 (센서, 브래킷, 한계).
원래 있던 `package://` 메시는 복사본에서도 여기 것을 찾아 쓴다 (`srf_simulator::robots::resolve_package_path`).

시험 `robot_descriptions_compose_the_parts` (`tests/test_sim.cpp`) 는 합친 파일이 두 부품 파일의 관절을 그대로 갖는지만 본다. 진짜 로봇과 견주지는 않는다.

## 라이선스

- `robotis/*`: URDF 와 메시는 ROBOTIS 의 것 (turtlebot3, turtlebot3_manipulation, open_manipulator), Apache License 2.0 — https://github.com/ROBOTIS-GIT
- `universal_robots/*`: srf-simulator 가 공개된 치수로 만든 것 (Universal Robots 의 메시는 없다), 이 저장소의 나머지와 같은 MIT
- 아래 로봇은 MuJoCo 모델에서 바꾼 것이다: 관절 · 무게 · 한계는 그대로고 메시는 가볍게 했다. package 마다 원본의 `LICENSE` 가 들어 있다.
  - `boston_dynamics/spot_description` BSD-3-Clause (Clearpath Robotics), `unitree/*` BSD-3-Clause (Unitree Robotics), `franka/*` · `the_robot_studio/*` · `skydio/*` Apache License 2.0, `bitcraze/*` MIT. 모두 https://github.com/google-deepmind/mujoco_menagerie 에서 받았다
  - `enactic/*` Apache License 2.0 — https://github.com/enactic
  - `pollen_robotics/*`: URDF 는 Apache License 2.0, **메시는 CC BY-NC-SA 4.0, 저작권 Pollen Robotics, 비상업용** (고친 것이다. 그 폴더의 `LICENSE-MODELS.md`) — https://github.com/pollen-robotics/microduck_rl
- `boston_dynamics/atlas_description` 은 공개된 [제원표](https://bostondynamics.com/wp-content/uploads/2026/01/atlas-spec-sheet.pdf)를 보고 **srf-simulator 가 만든 것**이다 (MIT): 전기 아틀라스는 공개된 모델이 없다. Boston Dynamics 의 파일은 들어 있지 않고 그 회사와 관계도 없다. Atlas 는 그 회사의 상표다. 키 · 무게 · 관절 수 · 팔을 든 높이는 제원표와 같고, 관절의 나눔과 한계 · 부분의 무게 · 치수는 어림이다.
