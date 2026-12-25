[English](architecture.md) · 한국어

# 구조

> **요약**: 스레드 하나가 `World` 하나를 일정한 속도로 한 걸음씩 돌린다. 걸음마다 로봇 App 들의 시계를 맞추고, 바뀌지 않는 새 스냅샷을 남긴다. 창은 스냅샷만 읽는다. 밖에서 월드를 바꾸는 일은 모두 `SimulationRunner::post()` 를 거친다. 라이브러리 자신은 노드를 띄우지 않는다: 로봇을 토픽에 잇는 것은 앱이다.

## 부분

```mermaid
flowchart LR
    subgraph SIM["시뮬레이터"]
        RUN["Simulation<br/>Runner"] --> W["World<br/>물건 · 로봇"]
        W --> P["Physics<br/>(MuJoCo)"]
        W --> REC["Snapshot<br/>Recorder"]
    end
    W -->|"다는 자리와<br/>콜백"| PL["플러그인과<br/>하드웨어 대역"]
    PL -->|토픽| APP["srf_engine<br/>App, 로봇마다<br/>하나"]
    REC -->|SnapshotStore| WIN["진실 창"]
```

| 부분 | 코드 | 하는 일 |
|---|---|---|
| 월드 | `world.hpp` | `World` 는 벽과 `WorldObject` 들의 주인이다. `step(dt)` 이 모든 것을 한 걸음 옮긴다. 토픽은 모른다 |
| 물리 | `physics.hpp` | `World::enable_physics()` 를 부른 뒤에만: 월드 전체가 MuJoCo 모델 하나, 걸음 2 ms. 몸을 더하거나 빼면 다음 걸음 전에 모델을 다시 만들고, 이름이 같은 관절은 상태를 이어 간다 |
| 로봇 | `robot.hpp`, `mounts/` | `SimulatorRobot` 은 자기 `state()` 도 주는 `WorldObject` 다. 하드웨어를 달 자리는 로봇이 구현하는 인터페이스다: `DriveMount`, `LidarMount`, `CameraMount`, `ArmMount` |
| 러너 | `runner.hpp` | `SimulationRunner`: 스레드, 빠르기 (`set_speed`), 큐 (`post`), 리스너 |
| 시뮬레이터 | `simulator.hpp`, `robot_slot.hpp` | `Simulator` 는 월드 하나, 러너 하나, 로봇 하나 이상을 묶는다. `RobotSlot` 은 로봇 하나와 그 App 이다 |
| 플러그인 | `sim_plugin.hpp`, `sensors/` | `ISimPlugin`: 이 저장소나 다른 저장소의 시뮬 하드웨어 (카메라, 라이다, 모터 보드). `RobotSlot::mount<…>()` 로 자기 자리를 찾는다 |
| 스냅샷 | `snapshot.hpp` | `SnapshotRecorder` 가 걸음마다 `SimulatorSnapshot` 을 만들고 `SnapshotStore` 가 가장 새것을 갖고 있는다 |
| 렌더러 | `render/` | 로봇 카메라와 `SceneWindow` 가 볼 장면을 GPU (Linux 는 EGL, macOS 는 CGL) 나 CPU 로 그린다 |
| 창 | `window/`, `view/`, `scene/` | `SimulatorWindow` (가볍다, 스냅샷으로) 와 `SceneWindow` (3D, 편집도 된다) |
| 자산 | `worlds/`, `objects/`, `robots/` | 만들어 둔 월드, 물건, 로봇 |

## 스레드

| 스레드 | 누가 시작하나 | 하는 일 | 함께 쓰는 데이터 |
|---|---|---|---|
| 시뮬레이션 | `SimulationRunner::start()` | 맡긴 일, `World::step`, 센서 콜백, 리스너. 러너가 도는 동안 월드를 만지는 유일한 스레드 | `post()` 의 큐 (mutex) |
| Qt | 앱 | `SnapshotStore::latest()` 를 그리고 `cmd_vel` 을 보낸다 | 스냅샷 포인터 (mutex). `SceneWindow` 는 `SharedScene` (mutex) |
| srf-engine 의 executor | 앱 | 노드 콜백. 예: `cmd_vel` → `set_command` | 로봇의 명령 (만들어 둔 로봇은 mutex) |
| 라이다 워커 | `SimulatedLidar3d` | 스캔 하나의 광선을 쏘고 점구름을 건넨다 | `RaySnapshot`, 자세들의 자기 사본 |
| 그리기 워커 | CPU 렌더러, 그림 한 장 동안 | 줄을 띠로 나눠 그리고 끝난다 (기본 4 개, 렌더 옵션의 `threads`) | 없음: 저마다 자기 줄이 있다 |

`start()` 를 부르지 않으면 스레드를 만들지 않는다: `step_once()` 가 부른 쪽 스레드에서 한 걸음을 돌리고 (시험이 이렇게 한다), 예외는 부른 쪽으로 간다. 예외를 잡는 것은 러너의 스레드뿐이다.

센서 콜백과 리스너는 걸음 안에서 돌므로, 거기서 느린 일을 하면 시뮬레이션이 느려진다. 3D 라이다처럼 다른 스레드에 넘긴다.

## 흐름

한 걸음과, 그다음 무엇이 잘못됐을 때:

```mermaid
sequenceDiagram
    participant U as 창이나 노드
    participant R as SimulationRunner
    participant W as World
    participant H as 대역이나 플러그인
    participant S as SnapshotStore
    U->>R: post(일)
    Note over R: 다음 걸음 시작
    R->>W: 맡긴 일 하기
    R->>W: step(dt)
    W->>H: 물건마다 tick: 센서 콜백
    alt 물리 켬
        Note over W: MuJoCo 가 돌고<br/>물건마다 맞춘다
    else 물리 끔
        Note over W: 원끼리 밀어내고<br/>벽 밖으로 민다
    end
    R->>R: 모든 App 의 시계 맞추기
    R->>S: 새 스냅샷
    U->>S: latest()
    alt 맡긴 일 · tick · 리스너가 예외를 던짐
        Note over R: 오류를 찍고<br/>이 걸음의 나머지를 버리고<br/>다음 걸음으로
    else 250 ms 넘게 늦음
        Note over R: 늦은 시간을 버린다
    end
```

- 예외가 나면 그 걸음은 던진 자리에서 끝난다: 큐에서 그 뒤에 있던 일은 사라지고, 그 걸음의 스냅샷이 없을 수 있다.
- `post()` 는 걸음을 절대 기다리지 않는다. 러너가 잠시 멈췄거나 꺼져 있으면 맡긴 일은 다음 걸음까지 큐에 남는다.
- `add_robot` 은 로봇을 먼저 `World::add()` 로 넣지 않았으면 `std::invalid_argument` 를, `start()` 뒤에 부르면 `std::logic_error` 를 던진다.
- `add_plugin` 은 플러그인의 `initialize` 를 바로 부른다. `shutdown` 은 `stop()` 이 아니라 `Simulator` 가 없어질 때 거꾸로 된 차례로 부른다. 플러그인의 주인은 앱이고, `Simulator` 보다 오래 살려 둔다.

## 상태

`SimulationRunner`:

```mermaid
stateDiagram-v2
    state "꺼짐" as Stopped
    state "도는 중" as Running
    state "잠시 멈춤" as Paused
    [*] --> Stopped
    Stopped --> Running: start()
    Running --> Paused: set_speed(0)
    Paused --> Running: set_speed(x), x 는 0 보다 큼
    Running --> Stopped: stop()
    Paused --> Stopped: stop()
```

- 빠르기는 `stop()` 과 `start()` 를 거쳐도 남는다: 빠르기 0 에서 멈췄으면 `start()` 는 멈춘 채로 시작한다.
- 잠시 멈춘 동안 스레드는 기다리고 시뮬레이션 시각도 서 있다. 그래서 시뮬레이션 시계를 쓰는 노드의 타이머도 선다.
- 새 빠르기는 기다리는 중이라도 바로 적용된다. 한 걸음의 길이는 그대로다.

## 메시지

이 저장소는 메시지를 정의하지 않는다. 센서와 데모 노드는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine/msgs.hpp`) 의 `sensor_msgs` (LaserScan, Imu, JointState, PointCloud2), `geometry_msgs/Twist`, `nav_msgs` (Odometry, OccupancyGrid), `tf2_msgs/TFMessage`, `std_msgs/String` 을 쓰고, 필드는 ROS 2 메시지와 같다. 데모의 토픽은 [README](../README_KO.md#데모가-publish-하는-topic) 에 있다.
