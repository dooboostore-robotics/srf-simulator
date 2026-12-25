# 설정 파일

[English](config.md)

월드는 YAML 파일 하나다. 그 파일만으로 되살아난다: `srf_simulator_world <월드.yaml> --picture out.png` 가 창 없이 돌린다. 길이 m, 각도 rad, 무게 kg, 시간 s. 모르는 칸이 있으면 파일 · 칸 · 아는 이름을 말하고 멈춘다.

| 파일 | 담는 것 | 읽기 |
|---|---|---|
| 월드 | `gravity`, `seed`, `ground`, `lighting`, `objects`, `robots` | `WorldConfig::load` |
| 물건 | 물건 하나, `extends` 로 부른다 | `ObjectConfig::load` |
| 물성 | `ground`, `objects`, `robots`: 재서 얻은 값, 월드의 값을 덮는다 (`--physics`) | `PhysicsConfig::load` |

```yaml
seed: 7
ground: {friction: 0.6}
objects:
  desk: {extends: package://srf_simulator/objects/desk.yaml, pose: {x: 2.0}}
  can_1: {extends: package://srf_simulator/objects/coca_cola_can.yaml, pose: {x: 0.5, yaw: 0.3}, friction: 0.35}
  can_2: {extends: package://srf_simulator/objects/coca_cola_can.yaml, generator: {crushed: true}}
```

`extends` 는 파일을 물려받는다. 다른 칸만 적는다. `이름: null` 은 물려받은 물건을 뺀다. `srf_simulator_world --objects` 가 물건 파일의 목록을 보인다.

## 물건

| 칸 | 뜻 |
|---|---|
| `body_type` | `static` (고정) 이나 `dynamic` (밀리고 집힌다. `mass` 가 있어야 한다) |
| `pose` | 밑면 가운데의 `x`, `y`, `z`, `roll`, `pitch`, `yaw`. 부모 기준. `static` 은 `yaw` 로만 돌린다 |
| `shape` … | 모양 하나: `box` (`size`), `cylinder` · `capsule` (`radius`, `height`), `sphere` (`radius`), `mesh` (`mesh`, `scale`; 그리기만) |
| `parts` | 이름을 붙인 여러 모양, 저마다 `pose` |
| `generator` | 모양을 코드가 만든다 (아래). `shape`, `parts`, `lights`, `contact_shadow` 와 같이 못 적는다 |
| `seed` | generator 가 어느 모습을 만드나 |
| `soft` | 로봇이 누르면 눌린다 (아래). `joint` 없는 `dynamic` 에만. 안 적으면 단단하다 |
| `objects` | 안의 물건들. 이름은 `부모/자식` |
| `joint` | 부모에 어떻게 붙나: `type` (`fixed`, `revolute`, `continuous`, `prismatic`), `axis`, `limit`, `damping`, `friction`, `position` |
| `articulated` | `false` 면 이 물건 안의 관절을 모두 그 자리에 굳힌다: 몸 하나가 되어 계산이 빠르다. 의자가 많은 월드에서 쓴다 |
| `path` | `points` 를 따라 스스로 간다 (아래). 세상 바로 아래의 `dynamic` 에만, `soft` 와는 같이 못 적는다 |
| `about` | `source`, `license`: 가져온 모델의 출처와 라이선스. 적어 두기만 하고 쓰지 않는다 |
| `urdf` | URDF 의 link 와 joint. 그때 `objects` 는 link 이름으로 값을 덮는다 |

### 물성

안 적은 칸은 코드의 값 그대로다.

| 칸 | 뜻 |
|---|---|
| `mass` | kg |
| `friction` | 미끄럼, 닿는 모든 것과. 적은 쪽이 안 적은 쪽을 이기고, 둘 다 적었으면 큰 값. 로봇 그리퍼만 빼고 |
| `grip_friction` | 그리퍼 패드와의 미끄럼 |
| `torsional_friction`, `rolling_friction` | m, 제자리에서 도는 것 · 구르는 것을 막는다. `dynamic` 은 바닥과만 |
| `restitution` | 빠르기의 비율이다 (튄 빠르기 / 떨어진 빠르기), 0 이상 1 미만. 높이는 그 제곱으로 간다: 0.6 을 1 m 에서 떨어뜨리면 0.36 m 까지 튄다. `dynamic` 은 바닥과만 |
| `contact_time` | s, 접촉이 얼마나 무른가 (작을수록 단단하다). 0.02, `restitution` 을 적었으면 0.005 |

**한계**

- `friction` 없이 `restitution` 이나 `contact_time` 만 적은 `static` 물건은 그 위에 놓인 것의 `friction` 을 덮고 (1.0 이 걸린다), `friction` 을 적은 물건은 그 위에서 덜 튄다. 고정 물건에 `friction` 도 적는다.
- `restitution` 을 높이로 잰 것, √(튄 높이 / 떨어뜨린 높이). 상자 · 원기둥 · 공, 걸음 2 ms:

| 적은 값 | 0.1 m 에서 | 0.3 m | 1 m | 0.3 m, `contact_time: 0.02` |
|---|---|---|---|---|
| 0.1 | 0.00 | 0.07 – 0.13 | 0.08 – 0.14 | 0.00 |
| 0.2 | 0.04 – 0.06 | 0.19 | 0.18 – 0.19 | 0.03 – 0.05 |
| 0.3 | 0.18 – 0.20 | 0.30 – 0.31 | 0.29 – 0.30 | 0.22 – 0.23 |
| 0.6 | 0.54 – 0.55 | 0.62 | 0.60 | 0.58 |
| 0.8 | 0.77 – 0.78 | 0.82 | 0.81 | 0.78 – 0.79 |

## 스스로 움직이는 물건 (`path`)

```yaml
truck:
  extends: package://srf_simulator/objects/forklift.yaml
  path: {speed: 1.2, stop_distance: 1.6, points: [{x: 17.5, y: 9.25, wait: 4}, {x: 3, y: 9.25, wait: 4, reverse: true}]}
```

| 칸 | 뜻 |
|---|---|
| `points` | 차례로 갈 월드의 자리: `x`, `y`, `wait` (s, 다다라서 쉰다), `reverse` (뒤로 간다) |
| `speed`, `turn_speed` | m/s, rad/s. 제자리에서 먼저 돌고 곧게 간다 |
| `loop` | 끝 점에서 처음 점으로. `false` 면 끝에서 선다 |
| `stop_distance` | m. 로봇이나 `path` 가 있는 다른 물건이 앞에 이만큼 가까우면 기다린다. 서로 기다리면 월드에 먼저 적힌 것이 간다 |
| `on` | `false` 면 서 있다 |

빠르기는 `objects/` 의 파일에, 점은 월드 파일에 적을 수 있다. 힘으로 가는 것이 아니라 정해진 대로 간다: 앞의 것을 밀고 저는 밀리지 않는다. 다만 무엇이 다른 것과의 사이에 1 cm 넘게 끼이면 선다. 시뮬레이션 시각으로만 가므로 다시 돌리면 똑같다. `worker.yaml` 은 간 거리만큼 팔다리를 젓고 `forklift.yaml` 은 바퀴를 굴린다. 작업자의 발이 몸을 받치는 것은 아니다.

`conveyor.yaml` 의 벨트는 마찰로 나른다. 벨트의 generator 에 `recycle: true` 를 적으면 끝까지 간 것을 한 걸음에 처음 자리로 되돌린다 (로봇이 닿아 있거나 0.5 초 안에 닿았던 것은 두고).

점을 안 적은 `worker.yaml` 은 generator 의 `task` 대로 있다: `stand` (서기), `sort` (두 손을 번갈아 뻗는 시늉, 집지는 않는다), `step` (한 발 내디딘 채), `any` (seed 가 고른다). 캔 · 병 · 팩 파일의 generator 에 `brand: false` 를 적으면 찍은 상표 그림 대신 seed 가 고른 우리 그림을 쓴다.

움직이는 물건의 진짜 자리는 `World::objects()` 에서 읽는다. 라이브러리가 내는 토픽은 없다.

## 눌리는 물건 (`soft`)

```yaml
can: {extends: package://srf_simulator/objects/coca_cola_can.yaml, soft: {}}          # 클래스의 값
bottle: {extends: package://srf_simulator/objects/pokemon_soda_bottle.yaml, soft: {yield: 0.004}}
```

| 칸 | 뜻 | 캔 | 빈 병 | 팩 |
|---|---|---|---|---|
| `stiffness` | N/m, 껍질 모서리 하나의 용수철 | 2800 | 700 | 680 |
| `core` | 끝까지 눌린 굵기 / 처음 굵기 | 0.92 | 0.85 | 0.85 |
| `yield` | m, 이보다 눌리면 자국이 남는다 | 0.0015 | 0.008 | 0.002 |
| `residue` | 반대쪽에서 펴도 남는, 가장 깊던 자국의 몫, 0 – 1. 안 적으면 다 펼 수 있다 | | | |

- 클래스의 값은 그리퍼가 쥘 수 있게 고른 어림이다. 다른 물건에는 값이 없다: `stiffness`, `core`, `yield` 를 적는다.
- 껍질은 로봇과만 닿는다. 바닥과 다른 물건에는 단단한 모양이 닿는다. 옆으로 (물건의 x · y) 만 눌리고 높이로는 안 눌린다: 캔을 위에서 밟아도 그대로다.
- 모서리 하나에 `stiffness` × `yield` (캔은 4.2 N) 를 넘으면 자국이 `core` 까지 계속 깊어진다.
- `grip_friction: 0.5` 를 적으면 캔 · 병 · 팩이 누른 힘의 0.49 – 0.55 배에서 미끄러진다 (높이의 35 – 70 %, 5 – 15 N). 불룩한 자리를 살짝 (5 N) 쥔 빈 병만 0.83 까지 버틴다.
- 눌리는 물건은 시간이 든다: 눌리는 캔 1 · 4 · 12 개일 때 2 ms 걸음 하나가 0.3 · 1.0 · 1.8 ms.
- 0.1 rad 기운 로봇의 판 위에 세우면 눌리는 물건은 넘어진다. 단단한 것은 선다.
- 자국은 저장되지 않는다. 읽은 월드의 물건은 멀쩡한 모습으로 시작한다.
- 코드에서는 `Solid` 를 물려받은 클래스가 `soft_defaults()` (값), `kept_after(press)` (남는 만큼), `dented(part)` (그리는 모양) 를 덮는다.

## generator 와 seed

```yaml
# data/objects/desk.yaml
body_type: dynamic
mass: 35
generator: {name: desk, width: 2.0, depth: 0.8, color: [0.95, 0.95, 0.94]}
```

무게와 움직이는지는 파일이 말하고, 부품은 코드가 만든다. 이름은 물건 파일에만 적는다. 월드 파일에서는 칸만 바꾼다 (`generator: {width: 1.2}`). 모르는 이름 · 칸, 틀린 값이면 아는 것을 말하고 멈춘다.

- `seed` 는 0 – 4294967295 의 정수나 `random` 이다. 안 적은 물건은 월드의 seed 와 자기 이름에서 얻는다: 캔마다 모습이 다르고, 이름을 바꾸면 모습도 바뀐다. 월드에 안 적으면 0.
- 코드가 만든 물건 안에 바로 적은 물건은 자기 `seed` 가 없으면 그 물건의 번호를 쓴다: 의자나 컨베이어의 조각끼리 크기와 색이 맞는다. 자기 `extends` 가 있는 것 (탁자 위의 캔) 은 저마다 다르다.
- 보통 값이 0 인 크기는 번호가 흔한 크기에서 고른다 (`conveyor`: 길이 2 – 4 m, 폭 0.4 – 0.8 m). 적은 수는 그대로 지킨다.
- `random` 은 켤 때 한 번 뽑아 로그에 적는다. 저장한 월드에는 `random` 이 아니라 그 숫자가 적힌다. 숫자를 적은 물건은 월드가 바뀌어도 모습이 그대로다.
- `srf_simulator_world <월드.yaml> --seed <숫자>|random` 이 파일을 이긴다.
- 저장한 월드에는 메시가 아니라 generator 와 seed 가 적힌다.

표는 앱이 넘긴다. 그래서 앱의 물건도 똑같이 부른다:

```cpp
Generators table = library_generators();
table["my_box"] = {srf_engine::yaml::parse("{side: 0.2}"),
                   [](const srf_engine::Json& o, std::uint32_t seed) { return std::make_unique<MyBox>(o["side"].as_double(), seed); }};
World world(WorldConfig::load(path, packages), make_robot, table);
```

맵은 받는 칸과 보통 값이다. 보통 값이 0 보다 큰 수는 0 보다 커야 한다.

## 저장

`save` 는 모두 적고, `save_changes` 는 `extends` 와 다른 칸만 적는다. 저장은 연 파일의 글에서 시작하므로 주석과 한 줄 맵이 남는다. 맨 위에 `extends` 가 있는 파일을 `save` 하면 다 풀어 새로 쓰고, 그 주석은 안 남는다.
