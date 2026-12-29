[English](README.md) · 한국어

# srf-simulator

**로봇을 만들기 전에 로봇을 시험해 본다.** 진짜 로봇과 같은 프로그램을 그대로 돌리는 가벼운 시뮬레이터다. [소개 페이지](https://dooboostore-robotics.github.io/simulator).

![팔 달린 TurtleBot3들이 사무실 책상 사이를 달리고 카메라가 위로 올라간다](docs/images/front/hero.gif)

*사무실에서 로봇들이 정해 둔 속도로 달린다. 시뮬레이션.*

| 바로 쓰는 방 | 바로 쓰는 로봇 | 같은 프로그램 |
|---|---|---|
| <img src="docs/images/front/room.jpg" width="250" alt="로봇 둘이 있는 벽돌 방"> | <img src="docs/images/front/arms.jpg" width="250" alt="팔이 셋 달린 로봇"> | <img src="docs/images/front/camera.jpg" width="250" alt="시뮬레이션 카메라의 컬러 영상과 깊이 영상"> |
| 사무실, 교실, 마을, 미로가 있다. seed를 바꾸면 가구와 물건의 모습이 달라져, 시험마다 조금씩 다른 방을 쓸 수 있다. | 팔이 있거나 없는 TurtleBot3, UR 팔, 드론이 있고, URDF나 C++ 몇 줄로 내 로봇도 만든다. 물리는 MuJoCo가 맡는다. | 시뮬레이션 라이다, IMU, 카메라, 바퀴가 드라이버 자리에 들어간다. 주행과 지도 코드는 바꾸지 않는다. |

## 해 보기: 사무실의 로봇

가구가 있는 사무실에 TurtleBot3를 놓고 2초 동안 달리며 라이다를 읽는다. 라이다가 한 바퀴 돌 때마다 한 줄을 찍는다. 잡음은 돌릴 때마다 다르다:

```text
0.1 s: x = 26.01 m, 3.02 m free ahead
0.2 s: x = 26.03 m, 2.99 m free ahead
0.3 s: x = 26.05 m, 2.96 m free ahead
```

```cpp
#include <cstdio>
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_simulator/world.hpp"

using namespace srf_simulator;

int main() {
  const auto paths = with_simulator_package({});
  World office(WorldConfig::load("package://srf_simulator/worlds/office.yaml", paths));  // 30 x 18 m, desks, chairs, doors, physics
  auto body = std::make_unique<robots::WheeledRobot>(RobotConfig::load("package://srf_simulator/robots/turtlebot3_waffle_pi.yaml", paths), /*noisy*/ true);
  auto& robot = *body;
  office.add(std::move(body), srf_engine::msgs::Pose2D{26.0, 8.0, 0.0});
  robot.set_scan_callback([&](const srf_engine::msgs::LaserScan& scan) {
    std::printf("%.1f s: x = %.2f m, %.2f m free ahead\n", office.time(), robot.pose.x, scan.ranges[0]);
  });

  srf_engine::msgs::Twist forward;
  forward.linear.x = 0.2;  // m/s
  robot.set_command(forward);
  for (int i = 0; i < 200; ++i) office.step(0.01);  // 2 s
}
```

창도 그래픽 카드도 필요 없다. MuJoCo가 이름에 대해 내는 경고 몇 줄은 해가 없다. [내 프로젝트에서 쓰기](#7-내-프로젝트에서-쓰기)의 `CMakeLists.txt`에 `srf_simulator::robots`도 링크해 빌드한다. 움직이는 것부터 보고 싶으면 [데모](#6-실행해-보기)를 돌린다.

## 무엇이 들어 있나

> **한 줄 요약**: 하드웨어 없이 실제 로봇과 **같은 로봇 스택**을 돌리는 가벼운 시뮬레이터다 (기본은 2.5D, 켜면 MuJoCo 3D 물리). 코어는 호출하는 쪽이 만든 `World`와 로봇을 고정 주기로 step 하고, 화면이 읽어 갈 **불변(immutable) snapshot**만 만든다. topic 연결(`cmd_vel`, `scan` …)은 앱이 "하드웨어 stub"으로 붙인다.

![시뮬레이터 truth view — 미로 world, TurtleBot3, puck, 노이즈 없는 lidar(빨간 점)](docs/images/simulator-truth-view.png)

*`srf_simulator` 데모의 truth view. 왼쪽 위 HUD에 시뮬레이션 시간, 실제 pose, 명령, 바퀴 각도가 나온다. 빨간 점은 노이즈 없는 lidar다. 이 단순한 화면은 로봇을 상자로 그린다.*

![srf-simulator로 만든 recycling-ws 월드: 낮은 벽으로 두른 카펫 바닥, 마커가 붙은 열린 수거함 셋, 팔 달린 TurtleBot3](docs/images/front/arena.jpg)

*같은 코어 위에 만든 프로젝트 world: [recycling-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/recycling-ws) 는 경기장, 수거함, 집을 물건, 팔, 시뮬레이션 RealSense 를 더하고, 전체 로봇 스택(nav, MoveIt 식 계획, detector)을 그대로 붙여 돌린다 — `./run-simulator-vizweb.sh`.*

![srf-simulator 로 만든 multi-control-ws 시뮬레이터: 나무 바닥과 바둑판 바닥이 있는 벽돌 방, TurtleBot3 두 대 (한 대는 팔이 달렸다), 오른쪽에 시뮬레이션 RealSense 컬러 · 깊이 영상](docs/images/room-two-robots.jpg)

*한 방에 로봇 여러 대, 저마다 제 앱: [multi-control-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/multi-control-ws) — `./run-simulator.sh --world room --robots 'robot1:turtlebot-manipulator,robot2:turtlebot@1.5;0;3.14'`.*

## 흐름

```mermaid
flowchart LR
  run["Simulation<br/>Runner<br/>초당 100 step"] --> world["World<br/>로봇 · 물건"]
  world -->|실제 상태| snap["Snapshot"]
  snap --> view["truth view"]
  world -->|센서 값| stub["하드웨어<br/>stub 또는<br/>플러그인"]
  stub -->|"scan · imu"| stack["로봇 스택<br/>실제 로봇과<br/>같은 node"]
  stack -->|cmd_vel| stub
  stub -->|명령| world
```

구성, 스레드, 한 step의 처음부터 끝까지: [구조](docs/architecture_KO.md). 월드와 물건을 YAML 파일로: [설정 파일](docs/config_KO.md). 시뮬 센서가 식과 얼마나 맞는지: [잰 값](#잰-값).

## 시작하기

블록을 순서대로 복사해 실행하면 된다. 2026-12-15에 macOS와 깨끗한 Ubuntu 24.04, 26.04 머신에서 실행해 확인했다; 1번의 libjpeg는 그 뒤에 더했다.

### 1. 준비물

CMake 3.25 이상, C++20 컴파일러, git, zlib · zstd · libsodium(srf-engine용), libjpeg(srf-localization용). truth view와 데모에는 Qt 6.4 이상이 필요하다 — Qt가 없으면 시뮬레이터 라이브러리만 빌드된다: 테스트도, 볼 화면도 없다. MuJoCo는 알아서 내려받아 빌드한다.

**macOS** — Xcode Command Line Tools(컴파일러, git, zlib)와 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd libsodium jpeg-turbo qt
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev libjpeg-dev qt6-base-dev
```

테스트 환경: macOS에서 Apple Clang 21(Xcode 27) + CMake 3.28, GCC 13 + CMake 3.28(Ubuntu 24.04), GCC 15 + CMake 4.2(Ubuntu 26.04). Qt는 6.9(Homebrew), 6.4(Ubuntu 24.04), 6.10(Ubuntu 26.04).

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/srf-simulator.git && cd srf-simulator
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

처음 configure 할 때 이 repo 옆에 없는 것들을 내려받는다: [srf-engine](https://github.com/dooboostore-robotics/srf-engine)(`../srf-engine`, `-DSRF_ENGINE_DIR=`, 없으면 GitHub의 `-DSRF_ENGINE_GIT_TAG=main`), 데모 뷰어 창에 쓰는 [srf-viz](https://github.com/dooboostore-robotics/srf-viz)(`../srf-viz`, `-DSRF_VIZ_DIR=`, 없으면 GitHub의 `-DSRF_VIZ_GIT_TAG=main`; Qt가 있을 때만), 데모의 odometry·EKF와 시험에 쓰는 [srf-localization](https://github.com/dooboostore-robotics/srf-localization)(`../srf-localization`, `-DSRF_LOCALIZATION_DIR=`, 없으면 GitHub의 `main`; 늘 configure 하고, 같은 방식으로 [srf-tf](https://github.com/dooboostore-robotics/srf-tf)를 데려온다), 그리고 설치된 MuJoCo 3.3+를 찾지 못하면 [MuJoCo](https://github.com/google-deepmind/mujoco) 3.3.0 — 그래서 네트워크가 필요하고 1분쯤 걸린다. `-DSRF_SIMULATOR_BUILD_DEMO=OFF`를 주면 데모를 건너뛴다. 진실 화면은 Qt 6.7 이상과 ShaderTools가 있으면 GPU(Qt RHI)로 그린다. `-DSRF_SIMULATOR_GPU=OFF`를 주면 GPU 경로를 빼고 만든다(실행할 때 `SRF_SIM_RENDER=cpu`로 CPU 렌더러를 고를 수도 있다). Qt 가 있으면 편집기가 USD 를 읽고 쓰는 데 쓰는 [LightUSD](https://github.com/lighttransport/tinyusdz) 1.0.0 도 내려받는다. `-DSRF_SIMULATOR_USD=OFF` 면 뺀다. 빌드를 빠르게 하려면 `-G Ninja`를 붙인다(`brew install ninja` / `sudo apt install ninja-build`).

### 4. 빌드

```bash
cmake --build build -j 4
```

첫 빌드는 MuJoCo까지 컴파일한다(몇 분 걸린다).

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1`이 나오면 된다(`srf_simulator_tests`: 물리, world, 로봇, 센서, runner).

### 6. 실행해 보기

```bash
./build/srf_simulator --duration 20
```

지도(`지도: 101x139 (5.1 x 7.0 m …)`), 로봇 모델, `Simulator: noisy=true, objects=32, nodes=6`이 로그에 찍히고 창 두 개가 열린다: truth view(실제 world 그대로)와 Qt 뷰어(로봇이 publish 하는 것만: 지도, 노이즈 섞인 scan, EKF pose, URDF). TurtleBot이 미로 안을 원을 그리며 돌고, 20초 뒤 데모가 끝난다. `--duration` 없이 실행하면 창을 닫을 때까지 돌고, W/A/S/D로 직접 운전한다. `--port 9000`을 붙이면 [웹 뷰어](https://github.com/dooboostore-robotics/srf-viz/blob/main/README_KO.md#시작하기)나 [srf 명령](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md#시작하기)이 붙을 수 있다(전체 옵션: `--help`와 [데모 실행](#데모-실행--srf_simulator)).

디스플레이가 없는 머신(SSH, 컨테이너)에서는 Qt가 화면 밖에 그리게 할 수 있다:

```bash
QT_QPA_PLATFORM=offscreen ./build/srf_simulator --duration 5
```

같은 시뮬레이션을 5초 동안 같은 로그로 돌리고(여기에 `This plugin does not support propagateSizeHints()` 같은 Qt 알림이 더 붙는다) 종료 코드 0으로 끝난다.

### 7. 내 프로젝트에서 쓰기

CMake의 FetchContent로(프로젝트에 이미 `srf_engine::srf_engine`과 `srf_localization::srf_localization`이 없으면 srf-engine과 srf-localization도 같이 따라온다):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_sim LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
set(SRF_SIMULATOR_BUILD_DEMO OFF)   # 데모가 아니라 내 앱
FetchContent_Declare(srf_simulator GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-simulator.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_simulator)

add_executable(my_sim main.cpp)
target_link_libraries(my_sim PRIVATE srf_simulator::assets)   # truth view까지 쓰려면 + srf_simulator::qt (Qt6)
```

또는 `libs/` 아래 git submodule로([srf-examples](https://github.com/dooboostore-robotics/srf-examples)가 이렇게 한다), engine을 먼저:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-simulator.git libs/srf-simulator
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-simulator)
target_link_libraries(my_sim PRIVATE srf_simulator::assets srf_simulator::qt)   # 또는 headless면 srf_simulator::srf_simulator 하나만
```

`GIT_TAG main`은 최신 커밋을 따라간다. 재현 가능한 빌드가 필요하면 커밋 해시로 고정한다. 나만의 world와 로봇을 만드는 법: [확장](#확장--직접-만드는-world와-로봇).

**기본 제공 물건** 은 파일이다, `data/objects/<이름>.yaml` (`srf_simulator_world --objects` 가 목록을 보인다): 책상, 사무용 의자, 모니터, 노트북, 벽, 문, 통창,
화분, 쓰레기, 기계, 사람 등. 모양 · 무게 · 물성을 파일이 말한다. 물건마다의 C++ 클래스는 없다. 클래스 하나, `Solid` (`objects/solid/`) 가 모두 만든다:
MuJoCo 에서 부딪히는 부품, 곡면 화면 메시 (`data/objects/meshes`, OBJ), 접촉 그림자,
`data/textures` 의 겉면 (ambientCG 의 CC0 재질 그림 + 노멀 · 거칠기 맵, `make_generated.py` 로 그린 그림 (벽돌 · 타일 · 잔디 · 러그 · 자판 … 은 맵도 같이 그린다) — `data/textures/LICENSE.md`).
`body_type: dynamic` 인 물건은 진실 화면에서 옮길 수 있고, `static` (벽 · 바닥 · 천장) 은 옮기지 않는다. `sensed: false` 인 부품은 화면에만 그린다 (사용감 얼룩 · 긁힘): 라이다 · 깊이 광선이 지나간다. 모든 칸: [설정 파일](docs/config_KO.md).

```yaml
# my_world.yaml
seed: 7                      # 제 seed 가 없는 물건은 이 수와 제 이름에서 모양을 고른다
objects:
  desk:  {extends: package://srf_simulator/objects/desk.yaml, pose: {x: 2.0, y: 1.0}}
  chair: {extends: package://srf_simulator/objects/office_chair.yaml, pose: {x: 2.0, y: 0.3, yaw: 1.57}}
```

코드에서 하나씩 놓을 때:

```cpp
#include "srf_simulator/objects/solid/solid.hpp"

const auto paths = with_simulator_package({});
world.enable_physics();  // 물건은 MuJoCo 몸이다
auto desk = ObjectConfig::load("package://srf_simulator/objects/desk.yaml", paths);
desk.seed = Seed{2};  // one_of 의 둘째. 안 적으면 파일에 적힌 책상 그대로
world.add(std::make_unique<Solid>(desk), srf_engine::msgs::Pose2D{2.0, 1.0, 0.0});
```

**분리수거 물품 · 미로 부품** (같은 라이브러리, 실물을 재고 직접 찍은 사진을 입혔다): `coca_cola_can.yaml` · `coca_cola_can_crushed.yaml` (250 ml),
`pokemon_soda_bottle.yaml` · `_bare` · `_crushed` (220 ml 5각 PET, 뒤가 비치는 플라스틱), `emong_carton_choco.yaml` · `emong_carton_matcha.yaml` 과 `_crushed` (190 ml 우유팩),
`acrylic_wall.yaml` (광택 있는 아크릴 미로 판), `cardboard_box.yaml` · `_crushed` (골판지 장애물 상자), `a4.yaml` (흰 A4 용지 한 장) · `a4_cross.yaml` (반 접은 자리를 검게 그은 것: 이어 깔면 십자 사이가 A4 한 장이다) · `a4_box.yaml` (그것을 앞면에 붙인 상자), `recycling_bin.yaml` (흰 수거함, 앞이 열림, 안쪽에 AprilTag),
`maze_pillar.yaml` (판이 만나는 곳의 파란 연결 기둥 · 자유 끝의 알루미늄 프로파일). 면이 모두 닫혀 있다 (캔 바닥 돔 · 뚜껑, 병 발 · 뚜껑, 우유팩 밑면 · 윗면) —
`builtin_objects_are_closed_top_and_bottom` 시험이 확인한다. 카펫 바닥 그림은 `carpet_floor`.
투명한 면은 `Surface::opacity` / `RobotVisual::opacity` 또는 알파가 있는 그림으로.

**노멀맵 · 거칠기 맵**은 GPU 진실 화면뿐 아니라 로봇 카메라 영상 (GPU · CPU 렌더러) 에도 그려진다. 색 그림 옆에 같은 확장자로 둔다:
`photo.jpg`, `photo_normal.jpg` (OpenGL 규약: 초록 = 그림 위쪽), `photo_rough.jpg` (흰색 = 거칠다) — 그리고 텍스처로 `photo.jpg` 를 준다.
둘 다 sRGB 변환 없이 값 그대로 읽는다. `gloss` 는 반사의 세기, 거칠기는 그 반사가 퍼지는 정도다 (0 = 좁고 밝다, 1 = 넓고 약하다).
`Surface::roughness` / `RobotVisual::roughness` 는 표면 전체에 값 하나를 주고 `_rough` 맵을 대신한다 (맵이 없는 표면에 쓴다. 재질마다의 값은 실측 맵에서 온 것으로 `roughness.hpp` 에 있다). `render::Material` 을 직접 채우는
코드는 `normal_map` · `rough_map` · `roughness` 를 넣는다. 셋 다 없으면 카메라 영상은 전과 픽셀까지 같다. 맵은 색 영상만 바꾼다:
깊이 · 물체 번호 · 라이다는 원래 모양을 본다. `RenderOptions::surface_maps = false` 면 맵을 안 쓴다. URDF 로봇에는 맵이 없고 (URDF 재질은 색뿐이고 STL · COLLADA (`.dae`,
재질의 색은 읽는다) 메시는 그림 없이 그린다) 거칠기만 있다: `wheel` 링크는 고무, 나머지는 플라스틱. 제공하는 물체는 모든 표면에 맵이나 값이 있다
(`every_provided_object_has_its_images_and_a_roughness` 시험). 둥근 면은 STL 메시까지 매끄럽게, 40° 넘게 꺾인 모서리는 날카롭게 그린다 (`smooth_normals`).

**금속**: `Surface::metallic` / `RobotVisual::metallic` / `render::Material::metallic` (0 ~ 1, 기본 0. `SolidPart::metal()` 은 1).
금속은 확산이 없다: 색이 곧 반사율 (F0) 이고, 등과 하늘 · 바닥 빛을 거울 방향으로 비춘다. 퍼지는 정도는 `gloss` 와 거칠기가 정한다. 다른 물체는 비치지 않는다
(환경 그림도 광선 추적도 없다). 맨 알루미늄 · 강철 · 크롬 · 황동에 쓴다. 칠한 쇠 · 녹 · 인쇄한 캔은 겉이 비금속이라 0 이다.
텍스처 옆에 `photo_metallic.jpg` (흰색 = 금속) 를 두면 자리마다 다르다. `metallic` 숫자를 적으면 그 값이 맵을 대신한다. 카메라 영상 (GPU · CPU) 과
3D 창에 그려지고, 조명이 없는 CPU (QPainter) 창에는 없다. 0 이면 영상이 전과 픽셀까지 같다. 깊이 · 번호 · 라이다는 바뀌지 않고, `surface_maps = false` 면 금속성도 안 쓴다.
실물 깊이 카메라는 번들거리는 금속에서 깊이가 자주 비는데 시뮬레이터에는 아직 없다. 금속 면이 있는 물체 목록은 `only_bare_metal_objects_are_metallic` 시험에 있다.

**seed 는 모양을 고른다.** 물건 파일의 `one_of` 에 다른 모양들이 있다 (찌그러진 캔, 다른 색의 의자, 낡은 자국). `seed: 0` 은 적힌 그대로, 1 은 `one_of` 의 첫째다.
물건에 `seed` 가 없으면 월드의 `seed` 와 물건의 이름에서 고르고, 월드에도 없으면 0 이다. 로봇에는 없다. 자세히: [모양 여럿](docs/config_KO.md#모양-여럿-one_of-과-seed).

### 8. 문제 해결

- **`build/srf_simulator`가 없다** — Qt를 찾지 못한 것이다(configure 출력에 `srf/simulator: Qt6를 찾지 못해 SimulatorWindow/앱은 건너뛴다`). Qt를 설치하고 다시 configure 한다. Homebrew가 아닌 CMake를 쓴다면 `-DCMAKE_PREFIX_PATH="$(brew --prefix qt)"`를 붙인다.
- **`Could NOT find JPEG`** — `libjpeg-dev`(Ubuntu)나 `jpeg-turbo`(Homebrew)를 설치한다. Homebrew 것을 그래도 못 찾으면 `-DCMAKE_PREFIX_PATH="$(brew --prefix jpeg-turbo)"`를 붙인다.
- **`qt.qpa.xcb: could not connect to display`** — 디스플레이가 없다. 위처럼 `QT_QPA_PLATFORM=offscreen`을 쓰거나 데스크톱 세션에서 실행한다.
- **MuJoCo 의존성에서 `Compatibility with CMake < 3.5 has been removed`로 configure가 실패한다** — CMake 4와 오래된 캐시 조합에서만 생긴다. 이 repo는 MuJoCo 자체에 `CMAKE_POLICY_VERSION_MINIMUM=3.5`를 설정하므로, `build/`를 지우고 다시 configure 한다.
- **첫 configure가 느리거나 clone 도중 실패한다** — srf-engine, srf-viz, MuJoCo와 그 의존성은 GitHub에서 받는다. 네트워크/프록시를 확인하거나, srf-engine과 srf-viz checkout을 이 repo 옆에 둔다.
- **`CMake 3.25 or higher is required`** — [Kitware APT 저장소](https://apt.kitware.com/)나 `pip install cmake`로 더 새 CMake를 설치한다.
- **빌드 중 머신이 심하게 느려지거나 컴파일러가 죽는다** — 기본 Makefile generator에서 숫자 없는 `-j`는 모든 컴파일 작업을 한꺼번에 시작한다. 그래서 여기 빌드 명령은 `-j 4`로 적었다. 코어와 RAM이 더 있으면 숫자를 올리거나(작업당 약 1 GB), 적당한 숫자를 알아서 고르는 `-G Ninja`로 configure 한다.

## 언제 쓰나

- 로봇 없이, 또는 로봇을 망가뜨릴 걱정 없이 navigation, SLAM, 제어 node를 돌려 볼 때
- 회귀 테스트에서 같은 seed로 **매번 같은 상황**을 재현할 때(`--seed`)
- 센서 노이즈(엔코더 미끄러짐, IMU bias, lidar dropout)를 켜고 끄며 알고리즘이 얼마나 버티는지 볼 때(`--no-noise`)
- 실제 값(시뮬레이터)과 로봇이 믿는 값(EKF, 지도)을 **나란히** 비교할 때

world의 물리는 두 단계다. 기본은 **바닥 평면 위의 원/박스 충돌 + ray casting**까지다. `World::enable_physics()`를 부르면 MuJoCo로 돈다: 3D 몸, 접촉, 마찰, 관절, 모터. 그보다 더 필요하면 Gazebo나 Isaac 같은 도구를 쓴다.

## 다이어그램 — 시뮬레이션 루프와 engine topic

```mermaid
flowchart TB
  subgraph SIM["시뮬레이션 스레드 (100 Hz)"]
    direction TB
    POST["post()로<br/>넣은 작업<br/>(예: puck<br/>옮기기)"] --> STEP["World::step(dt)<br/>① 객체 tick()<br/>② 객체끼리<br/>충돌<br/>③ 벽 밖으로"]
    STEP --> LIS["listener<br/>시계 맞추기<br/>snapshot 만들기"]
  end
  subgraph ROBOT["WheeledRobot (SimulatorRobot)"]
    TICK["tick()<br/>차동 구동<br/>lidar 10 Hz<br/>IMU 100 Hz<br/>(+ 노이즈)"]
  end
  STEP -.-> TICK
  LIS --> STORE[("SnapshotStore<br/>불변")]
  STORE --> VIEW["Qt truth view<br/>SimulatorWindow (16 ms)"]

  subgraph APP["데모 앱 연결 코드 (examples/demo)"]
    BR["RobotBridge node"]
    MP["MapPublisher node"]
  end
  TICK -- "scan / imu 콜백" --> BR
  BR -- "scan · imu<br/>joint_states" --> ENG(("SRF engine<br/>topic"))
  ENG -- "cmd_vel" --> BR
  BR -- "set_command()" --> TICK
  MP -- "map · tf_static<br/>slam_status" --> ENG
  VIEW -- "W/A/S/D → cmd_vel" --> ENG
  ENG --> NODES["로봇 스택<br/>실제 로봇과<br/>같은 node:<br/>odometry<br/>EKF<br/>robot_state_<br/>publisher"]
  ENG --> VIZ["뷰어<br/>Qt · web · TUI"]
```

핵심은 **두 세계가 분리되어 있다**는 점이다.

| | 실제 값 (시뮬레이터 코어) | 로봇이 아는 값 (SRF topic) |
|---|---|---|
| 만드는 곳 | `World`, `SimulatorRobot` | 앱의 하드웨어 stub(`RobotBridgeNode`) + 로봇 node |
| 노이즈 | 없음 | stub / 로봇 모델이 더함 |
| 보는 곳 | `SimulatorWindow` (truth view) | `VizWindow` / web / TUI |
| topic을 아는가 | **아니오** (srf topic과 무관) | 예 |

## 데모 실행 — `srf_simulator`

TurtleBot3 Waffle Pi를 미로 world에 놓고 실제 로봇과 같은 node(odometry, EKF, robot_state_publisher)를 붙인 데모다. 창이 두 개 열린다: truth view와 [Qt 뷰어](https://github.com/dooboostore-robotics/srf-viz/blob/main/README_KO.md).

[시작하기](#시작하기)대로 빌드한 뒤(Qt6 필요; srf-engine과 srf-viz는 이 repo 옆에 있는 것을 쓰거나 내려받는다):

```bash
./build/srf_simulator                       # 창 두 개 + 키보드 운전
./build/srf_simulator --port 9000         # 다른 장치(웹 뷰어, srf 명령)가 접속하게 함
```

srf workspace 안에서는 이 repo가 srf 옆(`../srf-simulator`, `-DSRF_SIMULATOR_DIR=`로 바꿀 수 있음)에 있으면 srf 자체 빌드가 자동으로 가져간다. 이때 바이너리는 `build/simulator/srf_simulator`다.

| 옵션 | 기본값 | 의미 |
|---|---|---|
| `--port PORT` | 꺼짐 | PeerNetwork로 `0.0.0.0:PORT`에서 대기. [웹 뷰어](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/web_KO.md), [srf 명령](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli_KO.md), [TUI](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/tui_KO.md)가 여기에 접속한다 |
| `--seed N` | 42 | 물건의 모습과 노이즈의 random seed |
| `--no-noise` | (노이즈 켜짐) | 센서 노이즈 끄기 |
| `--zoom DIST` | — | 두 화면의 카메라 거리 |
| `--duration SEC` | 무한 | 이 시간이 지나면 종료 |
| `--screenshot PATH` | — | `duration`(기본 4초) 뒤 Qt 뷰어 창을 PNG로 저장하고 종료 |
| `--screenshot-sim PATH` | — | 같은 기능, truth view용 |
| `--headless` | — | `--duration`이 없으면 4초 뒤 종료(아래 "주의할 점과 한계" 참고) |
| `-h`, `--help` | | 사용법 |

스크린샷 모드이거나 `--duration`을 주면 로봇이 바로 `v=0.16, w=0.28`로 원을 그리며 돌기 시작한다(맨 위 truth view 도 이렇게 찍었다).

```bash
# 이 문서의 이미지를 다시 찍는 법
./build/srf_simulator --duration 8 --screenshot viz.png --screenshot-sim truth.png
```

### Truth view 조작

| 입력 | 동작 |
|---|---|
| `W/A/S/D`, 방향키 | 운전(`cmd_vel` topic으로 publish — 로봇을 직접 건드리지 않는다) |
| `Q` / `Z` | 운전 속도 ×1.25 / ÷1.25 (0.25–4×) |
| `F` | 로봇 따라가기 켜기/끄기 |
| `L` | lidar 표시 켜기/끄기 |
| `T` | 천장: 자동 → 항상 보임 → 항상 숨김 |
| `C` 또는 `R` | 카메라 초기화 |
| 왼쪽 드래그 / 휠 | 회전 / 확대·축소 |
| 오른쪽 또는 가운데 드래그 | 이동 (보는 방향 기준) |
| `Alt`+드래그 | 물건 옮기기(높이는 `Alt+Shift`). `SimulatorView::set_move_object_handler`를 준 앱에서만 된다; 데모는 주지 않는다 |
| `Alt`+휠 | 커서 아래 물건 돌리기 (한 칸 15°), 조건은 위와 같다 |
| `Esc` | 창 닫기 |

### 데모가 publish 하는 topic

| Topic | 타입 | Publisher | 주기 |
|---|---|---|---|
| `scan` | `sensor_msgs/LaserScan` (360 빔, 0.12–3.5 m) | RobotBridge | 10 Hz |
| `imu` | `sensor_msgs/Imu` | RobotBridge | 100 Hz |
| `joint_states` | `sensor_msgs/JointState` (바퀴) | RobotBridge | 50 Hz |
| `cmd_vel` (subscribe) | `geometry_msgs/Twist` | RobotBridge | — |
| `map` | `nav_msgs/OccupancyGrid` (0.05 m) | MapPublisher | latched |
| `slam_status` | `std_msgs/String` = `localization` | MapPublisher | latched |
| `tf_static` | `map → odom` + URDF 고정 joint | MapPublisher, robot_state_publisher | latched |
| `robot_description` | URDF 문자열 | robot_state_publisher | latched |
| `odom` | `nav_msgs/Odometry` | diff_drive_odometry (바퀴 엔코더) | |
| `odometry/filtered`, `tf` | EKF 출력(odom + IMU 각속도) | ekf_filter_node | |

시간은 `SimulatedTimeSource`에서 온다. 매 step마다 world 시간이 engine 시계가 되므로 node의 `now()`와 timer가 시뮬레이션 시간을 따라간다.

## 센서

| 센서 | 구현 | 노이즈 (`noisy=true`) |
|---|---|---|
| Lidar (LDS-01) | `World::ray_distances()` — 벽 박스 + 센서 높이에 걸치는 원기둥 객체에 ray cast; `enable_physics()`를 켜면 실제 3D 형상에 쏜다. 360 빔, 10 Hz, 0.12–3.5 m, 장착 위치 x=-0.064 m · 높이 0.132 m (`turtlebot3_manipulation`: x=-0.024 m, 0.122 m, 팔이 그 자리에 선다) | 거리 σ 0.01 m, 1% dropout |
| IMU (MPU-9250) | 몸체 각속도와 가속도, 100 Hz | gyro σ 0.01 + bias 0.005 + bias random walk, accel σ 0.05 + bias 0.02 |
| 바퀴 엔코더 | 바퀴 각도 → `joint_states` | 4096 tick 양자화, 좌/우 미끄러짐 σ 0.05, 스케일 -1% / +1.5% (`enable_physics()`에서는 셋 다 없다: 각도는 그대로 나오고 바퀴가 접촉으로 미끄러진다) |
| 3D lidar | `sensors/lidar_3d.hpp`(`SimulatedLidar3d`), 물리 world에 더하는 플러그인: `PointCloud2`, 기본값은 Livox Mid-360 사양(광선 20 000개, 10 Hz, 0.1–40 m) | 거리 σ 0.02 m |
| 폰 IMU | `sensors/phone_imu.hpp`(`PhoneImu`): `CameraMount`가 있는 로봇에 묶은 폰의 IMU, 자기 시계와 늦음이 있다 | MEMS 노이즈와 bias |
| 카메라 | 자체 카메라는 **없다**. `mounts::CameraMount`가 카메라 시뮬에 로봇의 카메라 자세를 준다 ([준비된 로봇](#준비된-로봇) 참고) | — |

lidar는 객체 높이를 따진다: 센서보다 낮은 puck은 보이지 않고, 잡고 있는 객체(`held`)와 로봇 위에 실린 객체(`on_robot`)도 보이지 않는다.

## 구조와 동작 방식

```mermaid
classDiagram
  class World {
    +add_wall(Wall)
    +add(unique_ptr~WorldObject~, pose?) WorldObject
    +step(dt)
    +ray_distance(x, y, angle, height)
    +ray_distances(x, y, angles, height, out)
    +push_out(x, y, radius)
    +walls() / objects() / time()
  }
  class WorldObject {
    pose, radius, height, z
    mass, friction
    is_static, movable, graspable, held, on_robot
    sides, color
    +tick(time, dt)
    +kind() string
  }
  class SimulatorRobot {
    +state()* RobotState
  }
  class Simulator {
    +Simulator(Context&, World&, SimulatorRobot&, SimulatorOptions)
    +start() / stop()
    +runner() SimulationRunner&
    +snapshots() SnapshotStore&
  }
  class SimulationRunner {
    +add_listener(fn)
    +post(fn)
    +step_once()
  }
  class SnapshotStore {
    +set(shared_ptr~const SimulatorSnapshot~)
    +latest()
  }
  World "1" o-- "*" WorldObject
  WorldObject <|-- SimulatorRobot
  SimulatorRobot <|-- WheeledRobot
  WheeledRobot <|-- ArmRobot
  SimulatorRobot <|-- FlyingRobot
  WorldObject <|-- Solid
  Simulator --> World
  Simulator --> SimulationRunner
  Simulator --> SnapshotStore
```

- **`World`** — 벽 박스(`Wall`, `yaw`로 돌린다)와 객체들. `step(dt)`는 ① 모든 객체의 `tick()` ② 원-원 충돌(움직이는 객체끼리 서로 민다) ③ 벽 밖으로 밀어내기를 이 순서로 실행한다. srf topic과 무관하다. `enable_physics()`를 켜면 순서가 `tick()`(모터 명령) → MuJoCo step → 각 객체의 `sync()`가 되고, 2D 원 충돌은 쓰지 않는다.
- **`WorldObject`** — 바닥 위의 원기둥/각기둥 하나. `sides`가 3, 4, 6, 32이면 삼각형, 사각형, 육각형, 원으로 그리고, 0이면 snapshot에서 빠진다.
- **`SimulatorRobot`** — `WorldObject` + `state()`(명령, joint, 실제 lidar, 화면용 3D 조각 `RobotVisual`). 로봇은 스스로 움직이므로 `movable=false`다.
- **`SimulationRunner`** — world를 고정 간격으로 step 하는 스레드로, 실시간에 맞춰 돈다. **world는 이 스레드만 건드린다.** 다른 스레드(UI 등)는 `post(task)`로 작업을 넣고, 그 작업은 다음 step 전에 실행된다.
- **`Simulator`** — `World&` + `SimulatorRobot&`를 받아 Runner와 `SnapshotRecorder`를 연결한다. 로봇을 먼저 `World::add()`로 넣지 않았으면 생성자가 예외를 던진다. `SimulatorOptions::step_hz` 기본값은 100이다. 로봇이 여럿이면 `World&`만 주고 로봇마다 `add_robot(robot, app)`을 부른다(로봇마다 `srf_engine::App` 하나). `add_plugin(plugin)`은 시뮬레이션 하드웨어를 붙인다(`sim_plugin.hpp`).
- **불변 snapshot** — 매 step마다 새 `SimulatorSnapshot`(시간, 로봇 pose/명령/바퀴, 객체 목록, 실제 lidar, RobotVisual)을 만들어 `shared_ptr<const …>`로 바꿔 끼운다. 화면(Qt 스레드)은 `latest()`로 포인터만 가져가므로 시뮬레이션을 막지 않고, 반쯤 바뀐 값을 볼 일도 없다.
- **Qt truth view** — `SimulatorWindow`(별도 라이브러리 `srf_simulator::qt`)가 16 ms마다 최신 snapshot을 다시 그린다. 가능하면 GPU(Qt RHI), 아니면 QPainter로 그린다(`SRF_SIM_RENDER=cpu`면 QPainter 강제). 코어는 Qt를 전혀 모른다. 옆 패널(`QWidget`)을 넣어 줄 수 있다.
- **`SceneWindow`**(`srf_simulator::scene`, Qt6 OpenGLWidgets가 있을 때만) — 로봇 카메라와 같은 3D 렌더러로 그리는 두 번째 진실 창. 로봇 고르기, 일시정지(Space), 배속(`[` `]`), 장면 편집이 있다. 데모는 가벼운 `SimulatorWindow`를 쓴다.
- **Mounts**(`include/srf_simulator/mounts/`) — 시뮬레이션 하드웨어가 로봇에 붙는 자리: `DriveMount`, `LidarMount`, `CameraMount`, `ArmMount`. 로봇은 가진 것만 구현하고, 다른 레포의 하드웨어 시뮬이 `RobotSlot::mount<…>()`로 읽는다.
- **Headless** — `srf_simulator::srf_simulator`(코어)와 `srf_simulator::assets`는 Qt 없이 빌드된다. 디스플레이 없는 테스트나 학습에는 코어만 링크하고 `Simulator`를 돌리면 된다(`tests/test_sim.cpp`가 이렇게 한다).

| CMake target | 내용 | 의존 |
|---|---|---|
| `srf_simulator::srf_simulator` | World / Runner / Snapshot / Simulator, MuJoCo 물리 | `srf_engine::srf_engine` (Qt 없음) |
| `srf_simulator::assets` | `Solid` 와 `data/` 의 파일 (물건 · 월드), WheeledRobot, FlyingRobot, RobotBuilder, URDF 내보내기 | `srf_simulator::srf_simulator` |
| `srf_simulator::render` | 3D 장면 렌더러 (진실 화면과 로봇 카메라가 같이 쓴다) | `srf_simulator::srf_simulator`, Qt6 Gui |
| `srf_simulator::robots` | Arm, ArmRobot, ArmCollision | `srf_simulator::assets` + `srf_simulator::render` (Qt6) |
| `srf_simulator::qt` | SimulatorWindow (truth view) | Qt6 Widgets |
| `srf_simulator::scene` | SceneWindow (3D truth window), Qt6 OpenGLWidgets가 있을 때 | `srf_simulator::render`, Qt6 Widgets / OpenGL |
| `srf_simulator` | 데모 앱 | 위 전부 + `srf_viz::qt`, `srf_localization`, `SRF_BUILD_EXAMPLES=ON` |

## 확장 — 직접 만드는 world와 로봇

### World 만들기

월드는 YAML 파일 하나다:

```yaml
# corridor.yaml
gravity: 9.81
objects:
  wall_left:  {body_type: static, shape: box, size: [4.0, 0.05, 0.25], color: [0.9, 0.9, 0.9], pose: {y: 2.0}}
  wall_right: {body_type: static, shape: box, size: [4.0, 0.05, 0.25], color: [0.9, 0.9, 0.9], pose: {y: -2.0}}
  barrel:     {extends: package://srf_simulator/objects/barrel.yaml, pose: {x: 1.0, y: 0.5}}
```

```cpp
World world(WorldConfig::load("corridor.yaml", with_simulator_package({})));   // 물리가 켜진다
```

글보다 창이 편하면 `./build/srf_simulator_editor`: 좌표계만 있는 빈 공간에서 시작한다 ([편집기](#편집기)). 창 없이 본다: `srf_simulator_world corridor.yaml --picture corridor.png`. 파일에 적을 수 있는 모든 것: [설정 파일](docs/config_KO.md). 물리 없는 월드는 여전히 코드로 만든다: `World world; world.add_wall({0.0, 2.0, 2.0, 0.025, 0.25});` (center_x, center_y, half_x, half_y, height).

만들어 둔 월드, `package://srf_simulator/worlds/<이름>.yaml`:

| 월드 | 무엇 |
|---|---|
| `maze` | 4.48 × 6.37 m 미로와 puck |
| `room` | 빈 직사각형 방 |
| `office` | 30 × 18 m 사무실: 복도, 열린 사무 공간, 회의실 둘, 북쪽 방 넷 |
| `coworking` | 22 × 14 m 코워킹 사무실, 천장 2.9 m |
| `classroom` | 11 × 17 m 어수선한 교실. 손에 든 실물 카메라 녹화에서 크기와 길을 옮겼고 긴 벽 하나는 비어 있다 |
| `arena` | 4.8 × 4.4 m 카펫 위 아크릴 미로 |
| `blue-maze`, `blue-maze-2` | 파란 연결 기둥의 아크릴 미로 |
| `brick-room` | 5 × 4 m 벽돌 방 |
| `town` | 12 × 12 m 집과 열기구가 있는 네거리 |
| `recycling-facility` | 2.4 × 2.0 m 아크릴 미로와 수거함 셋 |
| `recycling-plant` | 24 × 14 m 재활용 선별장: 도는 컨베이어와 고르는 사람들, 지게차와 걷는 작업자, 압축 베일, 로봇 셀 |
| `cabinet` | 관절로 움직이는 서랍과 문이 있는 장 |

월드의 `seed` 는 물건의 모습을 바꾼다. 월드에 배치 (`one_of`, [docs/config_KO.md](docs/config_KO.md#월드의-배치-여럿)) 가 있으면 그 가운데 하나도 고른다. 배치가 없으면 자리와 문이 열린 각은 그대로다. 무엇을 옮기려면 그 월드를 `extends` 하는 파일에 새 `pose` 만 적는다.

### 편집기

`srf_simulator_editor` 는 이 파일들을 창에서 만들고 고친다: `./build/srf_simulator_editor [월드.yaml | 물건.yaml] [--package 이름=폴더] [--lang ko|en]`. 켜 둔 채로는 **언어** 메뉴에서 한국어와 영어를 바꾼다: 저장 안 한 것은 그대로 있고, 고른 언어를 기억한다. 파일을 주지 않으면 좌표계만 있는 빈 공간에서 시작한다.

![편집기: 왼쪽은 월드에 놓인 것, 가운데는 3D 화면, 오른쪽은 고른 것의 속성, 아래는 그림이 있는 파일 목록](docs/images/editor.png)

- **메뉴**: 월드 열기, 오브젝트 열기, 새 월드, 새 오브젝트, 저장, 다른 이름으로 저장, URDF · USD 가져오기, USD 내보내기, package 경로 설정, 종료.
- **파일** (아래): package 마다의 오브젝트 · 로봇 · 월드가 그림으로 보인다. 화면으로 끌어다 놓으면 바닥에, 또는 커서 밑에 있는 것 위에 놓인다. 로봇은 `robots` 항목도 같이 적히고, 늘 바닥에 선다. 오브젝트를 두 번 누르면 따로 뜨는 창에서 고치고, 월드는 이 창에 열린다. 메뉴로 연 파일은 *내 오브젝트* · *내 월드* 에 남는다. 주황 ● 는 저장하지 않은 파일이고, 열린 월드에는 고친 모습이 바로 나온다.
- **텍스처**: 파일 목록에 프로그램에 든 텍스처와 *내 텍스처* 가 그림으로 보인다. 내 그림 (png · jpg) 은 목록에 끌어다 놓거나 메뉴의 *텍스처 등록* 으로 넣는다. 목록은 그림이 있는 자리만 기억하고 복사하지 않는다: 복사는 *다른 이름으로 저장* 할 때 그 월드의 `textures/` 로 한다. 모양 위에 끌어다 놓거나, 모양을 고르고 두 번 누르면 입혀진다. 그림 한 장이 덮는 크기는 `texture_size` (안 적으면 1 m) 다. 옆에 있는 `_normal` · `_rough` · `_metallic` 그림은 저절로 따라간다.
- **URDF 가져오기** (Ctrl+I, 또는 화면에 끌어다 놓기): link 마다 물건 하나, joint 마다 우리 관절 하나가 된다. 그래서 모양 · 충돌 · 축을 고칠 수 있다. 관절의 종류 · 축 · 범위 · 감쇠 · 마찰과 무게는 그대로다. 고정된 무게 없는 link 는 부모와 합치고, 충돌용 메시는 거기에 맞는 상자 · 원기둥 · 공이 된다. `mimic` · planar 관절 · `.dae` 메시는 못 가져온다. 달라진 것은 창으로 알려 준다. URDF 를 그대로 쓰려면 `urdf` 칸에 적는다.
- **URDF 내보내기** (Ctrl+Shift+E, 오브젝트 창): ROS 2 패키지 `<이름>_description/` 을 쓴다 (`urdf/<이름>.urdf` 와 메시). 텍스처 (평균색으로 바꾼다) · 용수철 · 눌림 · 움직임 · 관절의 처음 값은 URDF 에 적을 자리가 없고, 무엇이 빠졌는지 창으로 알려 준다.
- **USD 가져오기** (Ctrl+I. 화면에 끌어다 놓거나 명령줄에 적어도 된다): `.usd` · `.usda` · `.usdc` · `.usdz` 를 고른다. 엔비디아의 [SimReady 모델](https://huggingface.co/datasets/nvidia/simready-assets) 이면 그 물건의 폴더를 통째로 받아 `simready_usd/` 안의 파일을 고른다. `문서/srf-simulator/objects/<이름>/` 에 우리 물건 (`.yaml` 과 메시 · 그림) 이 되고, 그 뒤로 원본은 필요 없다. 모양 · 재질 · 무게 · 마찰 · 반발을 가져온다. 부딪히는 모양은 알아서 만든다: 상자 · 원기둥 · 공 하나로 맞으면 그것으로, 아니면 상자 여럿으로. 통의 속은 비어 있다. 못 가져온 것은 창으로 알려 준다. 관절로 이어진 몸들은 물건 안의 물건이 되고, 저마다 무게와 자리와 `joint` 를 갖는다 (경첩 · 미끄럼, 한계 · 감쇠 · 용수철 · 지금 열린 만큼). 우리에게 없는 관절 (공 · 거리 · 자유) 과 고리를 이루는 관절은 못 가져온다. 상자 · 원기둥 · 캡슐 · 공으로 적힌 부딪히는 모양은 적힌 그대로 쓴다. 움직임 (애니메이션) 과 UsdPreviewSurface 가 아닌 재질은 안 가져온다. 모델의 라이선스를 지킨다: 옆에 있는 `LICENSE.txt` 는 같이 옮기고, SimReady 는 출처를 밝혀야 한다 (CC BY 4.0).
- **USD 내보내기** (Ctrl+E. 큰 창과 오브젝트 창 모두): 열린 월드나 오브젝트를 `.usdz` (그림까지 파일 하나) 나 `.usda` · `.usd` · `.usdc` (`textures/` 와 함께 폴더로) 로 쓴다. 모양 · 재질 · 부딪히는 모양 · 무게 · 마찰 · 반발 · 관절이 들어간다 (m, z 가 위). 색은 그림에 입혀 어느 프로그램에서나 보인다. URDF 로봇은 링크 · 무게 · 관성 · 부딪히는 모양 · 관절 · 한계 · 모터까지 articulation 으로 들어간다. 정해진 움직임 · 눌림 · 조명의 빛 · `one_of` 의 다른 모양은 못 담고, 무엇이 빠졌는지 창으로 알려 준다.
- **3D 화면**: 눌러서 고르고, 화살표 (x · y · z 로 옮기기)  · 고리 (x · y · z 로 돌리기) · 흰 네모 (크기) 를 끈다. 움직이는 물건과 로봇은 몸통을 바로 끌어도 옮겨진다. 벽 · 바닥은 한 번 누른 뒤에만 끌린다 (둘러보다가 옮기지 않게). 빈 곳 끌기 = 둘러보기, 오른쪽 끌기 = 화면 옮기기, 휠 = 확대, 오른쪽 클릭 = 메뉴. *맞춰 옮기기* 는 5 cm · 15° · 크기 0.1 씩 바뀐다.
- **충돌 모양** (C): 부딪히는 모양이 초록으로 비쳐 보인다. 하나를 골라 면의 네모를 끌면 크기가 바뀐다. *부품 > 충돌 모양* 으로 더하고, 오른쪽 클릭 메뉴로 보이는 모양에 맞춰 만들 수도 있다. `solid_…` 부품은 부딪히기만 하고 보이지 않는다.
- **관절과 뼈** (오브젝트 창, B): 뼈는 관절에서 그 관절이 움직이는 것의 가운데까지다. *관절* 메뉴로 고른 것을 돌게 · 끝없이 돌게 · 밀리게 · 고정으로 바꾼다. 부품을 고르면 떼어서 잇는다. 고른 관절에서 노란 손잡이 = 지금 값, 흰 네모 = 범위, 보라 = 축 (어느 방향이든. x · y · z 가까이에서는 거기에 붙고, *맞춰 옮기기* 면 45° 마다). 왼쪽 나무에서 다른 것 위로 끌면 그 안으로 들어간다. *관절 자리만* (O) 은 모양을 두고 관절만 옮기고, *움직여 보기* (P) 는 관절을 모두 움직여 본다.
- **G · R · S**: 마우스로 옮기기 · 돌리기 · 크기. 이어서 X · Y · Z = 축 하나로, 숫자 = 정확한 값, Enter 나 누르기 = 끝, Esc = 그만. 1 · 3 · 7 · 0 = 앞 · 옆 · 위 · 비스듬히 보기.
- **움직임** 은 애니메이션 프로그램처럼 만든다: 화면 아래 **+ 움직임 만들기** 를 누르고, 빨간 막대를 어느 순간으로 옮기고, 화면에서 물건을 끌거나 돌린다. 그러면 그 순간의 키가 찍힌다. 이러는 동안 화면에 빨간 테두리가 있고, Esc 나 **● 움직임 편집** 으로 원래 자리로 돌아온다.
  - 오브젝트 전체, 관절로 붙은 것 (문을 바로 잡아끈다), 월드에 놓인 것이 모두 같다. 관절이 없어도 통째로 구르고 미끄러진다.
  - 타임라인은 위치 · 회전마다 한 줄, 관절이면 한 줄이다. 줄 앞의 숫자는 빨간 막대 순간의 값이고, 숫자를 쳐도 키가 찍힌다. ◆ 는 적은 키, ◇ 는 안 적어서 파일에 적힌 자리인 곳이다.
  - ◆ 를 끌면 옮기고, 빈 곳을 끌면 여러 개를 고르고, 줄을 두 번 누르면 키를 넣고, 오른쪽 클릭으로 복사 · 붙여넣기 · 지우기를 한다. 끝 너머로 끌면 움직임이 길어진다. **길이** 는 전체를 늘이고 줄인다.
  - **속도 곡선**: 타임라인 맨 윗줄에 키 사이의 곡선이 그려져 있다. 그것을 누르면 (또는 곡선 단추) 고르는 창이 뜬다: 일정하게 · 부드럽게 · 천천히 시작 · 천천히 끝 · 넘었다 옴 · 뺐다 감 · 멈췄다 톡. 파란 점 두 개를 끌면 내 곡선이 된다. **모든 구간에 똑같이** 는 전체에 쓴다.
  - 글쇠: Space 재생, ← → 조금씩 (Shift 와 함께면 다음 키로), K 키 넣기, Delete 지우기, Ctrl+C / Ctrl+V 복사.
  - 한 번 · 계속 · 왕복은 타임라인 위에서, CSS 의 나머지 말은 속성에서 고른다. **움직임** 단추에는 만들어 둔 것도 있다: 위아래로 · 계속 돌기 · 왔다 갔다.
- **길 따라 다니기** (월드에서 오른쪽 클릭): 바닥의 점을 끌고, 점 사이의 작은 동그라미를 눌러 점을 더한다. 점을 오른쪽 클릭하면 쉬기 · 뒤로 오기 · 지우기.
- **나무** (왼쪽): 월드나 오브젝트에 든 모든 것. 두 번 누르면 그 물건의 원본 파일이 열린다.
- **속성** (오른쪽): 밝은 이름은 이 파일에 적힌 것, 흐린 이름은 `extends` 로 물려받은 것. ✕ 는 물려받은 값으로 되돌린다. 숫자 앞의 글자나 화살표를 좌우로 끌면 값이 바뀐다. 둘째 탭은 YAML 글이다. 틀린 값은 빨간 줄이 까닭을 말하고 마지막으로 맞던 모습이 남는다.
- **더블클릭**: 그 오브젝트의 파일을 편집한다. 월드에 바로 적힌 것은 파일이 없으므로, 파일로 만들지 물어본다.
- **모양 여럿과 seed**: 오브젝트 창 위의 탭이 그 오브젝트의 모양들이다 (`원본`, `shape_2 · seed 1` …). `+` 로 더하고, 탭을 두 번 눌러 이름을, 오른쪽 클릭으로 복제 · 지우기를 한다. 원본은 seed 가 없을 때의 모양이고 (seed 0 도 원본이다), 나머지는 원본을 물려받는다: 흐린 칸은 물려받은 값, 고친 칸만 그 모양의 것이고 `✕` 가 되돌린다. 지운 부품은 그 모양에서만 빠진다 (오른쪽 클릭 → 되살리기). **seed 넣어 보기** 는 그 수가 고르는 모양을 보기만 한다 (🎲 = 아무 수나). 월드 창의 같은 줄에는 월드의 seed 와 🎲 다시 뽑기가 있고, 오브젝트마다 seed · 모양 · 그렇게 고른 까닭을 속성 창에서 다룬다. 움직임도, 안에 든 물건도 모양마다 다르게 할 수 있다: 한 탭에서만 서랍이 더 길거나, 더 열리거나, 다르게 움직이거나, 없을 수 있다.
- **월드의 배치 여럿**: 월드에도 같은 탭이 있다. 탭 하나가 다른 배치이고 (`원본`, `layout_2 · seed 1` …) 월드의 seed 가 고른다. 탭에서 오브젝트를 옮기고 더하고 빼면 그 배치만 바뀐다. 로봇은 모든 배치에 있다.
- **플레이** (▶, Ctrl+P): 월드를 물리로 돌린다. W A S D 로 고른 로봇 (안 골랐으면 첫 로봇) 을 몰고, 움직이는 물건은 끌어서 밀어 본다. Space = 잠깐 멈춤, 0.25 – 10 배속. 멈추면 파일에 적힌 자리로 돌아간다: 돌린 결과는 저장되지 않는다.
- **단축키**: Ctrl+Z / Ctrl+Shift+Z 되돌리기 · 다시 하기, Ctrl+D 복제, Delete 지우기, F2 이름 바꾸기, F 고른 것 보기, Shift+F 전체 보기 (맥은 Cmd).
- **저장**: 덮어쓰기 또는 다른 이름으로 저장. 라이브러리가 주는 파일은 다른 이름으로만 저장된다.
- **다른 이름으로 저장하면 그것만의 폴더가 된다**: `my_room.yaml` 은 `my_room/my_room.yaml` 이 되고, 쓰는 것이 모두 (시뮬레이터에 든 것도) 그 옆에 들어간다: `objects/` · `meshes/` · `textures/` · `robots/` (URDF 와 메시) · 라이선스 글. 밖을 가리키는 것이 없어 폴더째 옮기거나 압축해 남에게 줄 수 있다. 그냥 *저장* 은 연 파일만 쓴다: 그 뒤에 목록에서 새로 놓은 물건은 다시 *다른 이름으로 저장* 할 때까지 원래 자리를 가리킨다.

### GOD 모드: 도는 세상에 끼어들기

시뮬레이터 창이나 편집기에서 **GOD 모드** 단추 (G) 를 누르면 (편집기가 멈춰 있으면 플레이부터 한다) 커서 자리에 손이 나온다. 실제 세상에서는 로봇이 뜻하지 않은 일을 사람들이 한다. 그것을 해 보는 도구다.

| 도구 (1 – 7) | 왼쪽 단추 | |
|---|---|---|
| 손 | 클릭: 치기 · 누르고 있기: 누르기 · 누른 채 끌기: 문지르기, 굴리기 | 손 옆의 숫자는 잰 힘이다 |
| 망치 | 손과 같고, 세 배로 친다 | |
| 바람 | 누르고 있기: 분다 | 닿는 것만 민다. 뒤에 가린 것은 안 민다 |
| 떨어뜨리기 | 클릭: 고른 물건이 떨어진다 | 목록에서, 또는 아무 오브젝트 파일 |
| 지진 | 누르고 있기: 땅이 흔들린다 | |
| 물 붓기 | 누르고 있기: 물이 쏟아진다 | |
| 비 | 누르고 있기: 커서 둘레에 비가 온다 | |

오른쪽 단추는 어느 도구에서나 집는다: 끌면 따라오고, 휠로 높이고, 움직이며 놓으면 던진다. 문 · 서랍은 잡은 자리가 끌려오고, 로봇도 집힌다. 움직일 것이 없는 곳 (바닥 · 벽) 을 끌면 평소처럼 화면이 돈다 (왼쪽) · 옮겨진다 (오른쪽); 바람 · 지진 · 물 · 비는 왼쪽 단추를 바닥에도 쓰므로 오른쪽 끌기로 돌린다 (왼쪽을 누르고 있는 동안에도). Esc = 그만.

- **힘**은 N 이다 (1 – 1000. 막대, 또는 누르는 동안 휠). 치기는 그 힘을 0.1 초 준 만큼, 들기는 그 힘의 10 배까지, 바람은 가까이의 0.1 m² 가 받는 힘, 지진은 1 N 마다 0.1 m/s² 이다.
- 편집이 아니라 물리다: 손은 1 kg 의 몸이라 말랑한 것은 눌리고 무거운 것은 버틴다. 로봇의 카메라와 라이다도 손을 본다.
- **미끄러운 바닥 · 거친 바닥**: `slippery_plate` · `rough_plate` · `water_puddle` 을 떨어뜨린다. 마찰이 다른 2 – 3 mm 두께의 물건이라 바퀴가 올라탄다.
- **물과 비는 작은 공이다** (많아야 160 개, 하나에 2 초). 액체 계산이 아니다: 가벼운 것을 밀고 센서에도 보이지만, 컵에 차거나 물결이 치거나 바닥을 적시지는 않는다 (젖은 자리는 물웅덩이로).
- 멀리서 보면 손도 커진다. 시뮬레이션을 멈춘 동안에는 손도 멈춘다.
- 3D 물리가 있는 월드에서만 된다. 손은 `WorldConfig` 에 안 적히고, 떨어뜨린 것은 보통 물건이 된다. 코드에서는 `God` (`god.hpp`) 을 월드에 더하고 `GodLink` 에 적는다.

### 로봇 만들기

```cpp
#include "srf_simulator/robot.hpp"

class MyRobot final : public srf_simulator::SimulatorRobot {
 public:
  MyRobot() { radius = 0.2; height = 0.15; }
  void tick(double time, double dt) override {
    // 명령으로 pose를 적분하고 센서를 샘플링 (ray cast는 World* world 사용: world->ray_distances(...))
  }
  srf_simulator::RobotState state() const override {
    srf_simulator::RobotState s;
    // s.scan_ranges, s.scan_pose, s.visuals (Box/Cylinder 조각)를 채운다
    return s;
  }
};
```

### Engine에 붙이기

```cpp
#include "srf_simulator/simulator.hpp"

MyWorld world;
auto* robot = static_cast<MyRobot*>(world.add(std::make_unique<MyRobot>()));   // 먼저 world에 넣는다

srf_simulator::Simulator simulator(app.context(), world, *robot);   // Context가 SimulatedTimeSource를 쓰면 시계도 따라간다
simulator.start();
auto snapshot = simulator.snapshots().latest();                     // 화면 / telemetry용
```

topic 연결은 앱이 한다. 실제 로봇과 같은 로봇 스택을 쓰려면 실제 하드웨어 드라이버와 **같은 topic 인터페이스**를 가진 시뮬레이션 stub node를 만든다 — 데모의 `examples/demo/robot_bridge_node.cpp`가 그 예다(`cmd_vel` → `set_command`, 센서 콜백 → `scan`/`imu`, timer → `joint_states`). 센서 노이즈는 stub(또는 로봇 모델)이 더하고, truth view는 노이즈 없는 snapshot을 그린다.

truth view에 패널을 붙이려면:

```cpp
#include "srf_simulator/simulator_window.hpp"

auto* arm_panel = new ArmPanel(robot);  // 앱이 만든 QWidget
srf_simulator::SimulatorWindow window(world.walls(), simulator.snapshots(), node, "cmd_vel", {arm_panel});
```

## 준비된 로봇

로봇은 파일 하나, `data/robots/<이름>.yaml` 이다: 모양을 정하는 URDF 를 가리키고, URDF 에 없는 것 (바퀴 크기, 모터, 센서, 팔, link 의 마찰) 을 적는다. 월드에서는 `robots` 에 놓는다 ([칸](docs/config_KO.md#로봇-robots)). 클래스 셋이 모두 돌린다:

| 클래스 | 흉내 내는 것 |
|---|---|
| `robots::WheeledRobot` | 차동 구동, 라이다, IMU, 바퀴 encoder, 카메라를 다는 `CameraMount` ([센서](#센서) 참고). 물리 월드 (`World::enable_physics`) 에서는 URDF 로 몸을 만들고 바퀴 속도 모터로 굴린다. 아니면 기구학 |
| `robots::ArmRobot` | `WheeledRobot` + 팔: 사다리꼴 프로파일의 위치 모터, 힘 한도 2손가락 그리퍼, SRDF 로 자기 충돌 검사 (`ArmCollision`), 쥠 판정. `drive` 가 없으면 바닥에 고정된 팔이다 |
| `robots::FlyingRobot` | 몸 좌표 `Twist` (`linear.x/y/z`, `angular.z`) 를 시정수 0.3 s 로 따라간다. `altitude` 까지 뜨고 `linear.z` 로 목표 높이를 바꾼다 (0–10 m, 0.5 m/s). 자기보다 낮은 벽·물체는 넘어간다. roll·pitch·추력은 없다. 센서는 자기 odometry 뿐 (`set_odom_callback`, 50 Hz, `noisy` 면 흘러간다) |

| 파일 | 로봇 |
|---|---|
| `turtlebot3_waffle_pi` | ROBOTIS TurtleBot3 Waffle Pi |
| `turtlebot3_manipulation` | Waffle Pi + OpenMANIPULATOR-X. RealSense 없음 — 센서를 더 단 로봇은 제 URDF · SRDF 사본을 가리키는 제 파일을 쓴다 |
| `ur5e`, `ur3e` | UR 6축 팔, 도구 없음. UR3e 의 모터 게인은 어림이다 |
| `drone` | srf 의 간단한 드론 |

데모 앱은 `turtlebot3_waffle_pi` 만 쓴다. `World::push_out(x, y, radius, bottom)` 은 높이가 `bottom` 이하인 벽을 건너뛴다. runner 의 한 step 안에서 난 예외는 stderr 에 찍고 시뮬레이션은 계속 돈다.

`srf_simulator::robots`의 공용 도우미: `RobotBuilder`(물체 · 형상 · 관절 · 모터로 MuJoCo 로봇 몸을 쌓는다), `ArmCollision`(URDF + SRDF 로 자기 충돌 검사), `export_urdf()`(쌓은 몸을 URDF 글로 내보낸다), `UrdfRobotVisualizer`(URDF 의 visual 을 진실 화면에 그린다).

### 로봇 몸 설명 (URDF)

`data/robots/<제조사>/<ROS 패키지>/`에 srf-simulator가 주는 로봇의 설명(URDF · SRDF · 메시)이 있다: `robotis/turtlebot3_description`(Waffle Pi, 메시), `robotis/open_manipulator_x_description`(팔, 메시), `robotis/turtlebot3_manipulation_description`(둘의 조합 + SRDF), `universal_robots/ur_description`(UR5e, UR3e), `drone_description`.
이 파일들은 서비스, 시작점이다. srf-simulator가 실제 로봇과 맞는다고 주장하지 않는다. 앱은 출발점으로 삼은 것을 자기 폴더에 복사해 자기 로봇에 맞게 고친다(센서, 브래킷, 한계). 복사본에서도 순정 부품의 `package://` 메시는 여기서 찾는다(`resolve_package_path`). 파일 위치는 `robot_description(relative)`와 `robots_directory()`가 준다.

## 잰 값

2026-12-23, 노트북(GPU: RTX 5060 Laptop), 시뮬레이션, `srf_simulator_tests` 한 번(시험 58개 통과, 77초). 아직 안 잰 것: world가 실시간보다 얼마나 빨리 도는지와 CPU 부하(노트북도 로봇의 컴퓨터도), 시뮬 센서와 같은 실물 센서의 비교.

| 무엇 | 잰 값 |
|---|---|
| 카메라 영상, GPU와 CPU 렌더러 | 255 단계 가운데 평균 차 0.001; 3 단계 넘게 다른 픽셀은 많아야 0.002 % |

## 주의할 점과 한계

- **기본은 2.5D**: 바닥 평면 위에서 원(객체)과 박스(벽) 사이 충돌만 있고, 경사와 관절 동역학은 없다. `World::enable_physics()`가 MuJoCo(3D 접촉, 마찰, 관절, 모터)를 켠다.
- 데모의 지도는 `Wall::yaw`를 무시한다: 돌린 벽이 `map`에는 안 돌린 채로 그려진다(데모의 미로에는 돌린 벽이 없다).
- **자체 카메라 없음**: 내장 센서는 lidar, IMU, 바퀴 엔코더다. 로봇의 카메라는 `CameraMount`로 붙는 카메라 시뮬이 준다.
- 데모의 `--headless`는 창을 숨기지 않는다(Qt 창은 그대로 열리고, 종료 시간만 4초로 정한다). 디스플레이가 없는 머신에서는 `QT_QPA_PLATFORM=offscreen`을 쓰거나 코어만 링크하는 앱을 직접 만든다.
- 데모는 SLAM 대신 지도를 이미 안다고 보고 `map → odom`을 static TF로 publish 한다.
- `SimulationRunner` 단독으로는 기본 60 Hz이고, `Simulator`를 거치면 `SimulatorOptions::step_hz`(기본 100 Hz)를 쓴다.
- 기본은 실시간에 맞춰 돈다. `SimulationRunner::set_speed(x)`(`Simulator::runner()`로 접근)가 배속을 정한다: 2.0 = 두 배, 최대 200×, 0 = 일시정지. step 간격은 그대로다. step이 조금 밀리면 여러 번 연달아 돌려 따라잡고, 250 ms보다 더 밀리면 따라잡지 않고 그 시간을 버린다. `step_once()`로 직접 한 step씩 돌릴 수도 있다.

## 관련 문서

- [뷰어 (viz)](https://github.com/dooboostore-robotics/srf-viz/blob/main/README_KO.md) — 시뮬레이터에 붙일 Qt / web / TUI 뷰어
- [srf 명령](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli_KO.md), [녹화와 재생](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag_KO.md) — 회귀 테스트용으로 시뮬레이션 데이터 녹화
- [Engine 개념](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README_KO.md) — Context, 시간 소스, node
- [Peer network](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network_KO.md) — `--port`로 다른 장치와 연결

## 소스 위치

- `include/srf_simulator/` — `world.hpp`, `physics.hpp`, `robot.hpp`, `runner.hpp`, `snapshot.hpp`, `simulator.hpp`, `sim_plugin.hpp`, `simulator_window.hpp`, `sensors/`, `mounts/`
- `src/` — 구현, `include/srf_simulator/`와 같은 구조(`window/simulator_window.cpp`가 Qt truth view)
- `data/objects/`, `data/worlds/`, `data/robots/` — 미리 만들어 둔 물건 · 월드 · 로봇 (YAML, 메시, URDF, SRDF) · `src/config/` 가 읽고 `src/objects/solid/` 와 `src/robots/` 가 돌린다
- `examples/demo/` — `srf_simulator` 데모(`main.cpp`, `robot_bridge_node.*`, `map_publisher_node.*`)
- `tests/test_sim.cpp`(코어, 로봇), `test_lidar_3d.cpp`, `test_phone_imu.cpp`, `test_surface_maps.cpp`, `test_config.cpp`, `test_library.cpp`(`data/` 의 모든 파일), `test_seed.cpp`
- `tools/` — `object_gallery.cpp`(타깃 `srf_simulator_object_gallery`: 제공하는 물건의 그림), `world.cpp`(타깃 `srf_simulator_world`: 월드 파일을 창 없이 돌린다)
- `src/main.cpp`, `src/editor/` — 편집기 (타깃 `srf_simulator_editor`): `documents` (연 파일 · 되돌리기 · 저장), `stage` + `drawing` (3D 화면 · 그림), `library` (파일 목록), `outline` (나무), `inspector` + `fields` (속성), `windows`
- `src/robots/urdf_convert.cpp` — URDF ↔ 물건 (`import_urdf`, `export_urdf`)
- `src/usd/` — USD 가져오기 · 내보내기 (타깃 `srf_simulator::usd`): `usd_import` (`import_usd(파일, 폴더)`: 읽어서 물건으로 쓴다), `collision_fit` (부딪히는 모양), `usd_export` (`export_usd(월드, 파일)`)

## 디렉터리 구성

```
include/srf_simulator/   공개 헤더 (namespace srf_simulator)
src/                     구현, include/와 같은 트리
examples/demo/           srf_simulator 데모 앱
tests/                   유닛 테스트
tools/                   월드를 창 없이 돌리기, 물건 갤러리
data/                    물건 · 월드 · 로봇 (YAML, 메시, 텍스처)
docs/                    구조 문서, 이미지
```

CMake target: [구조와 동작 방식](#구조와-동작-방식)의 표.

## 라이선스

MIT — [LICENSE](LICENSE) 참고.

`data/robots/` 의 로봇 몇은 원본의 라이선스를 따른다. `data/robots/pollen_robotics/` 의 메시는 **비상업용**이다 (CC BY-NC-SA 4.0). 상업용으로 쓰려면 그 폴더를 지운다. [로봇 디스크립션](data/robots/README_KO.md)을 보라.
