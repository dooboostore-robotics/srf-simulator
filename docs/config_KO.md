# 설정 파일

[English](config.md)

월드는 YAML 파일 하나다. 그 파일만으로 되살아난다: `srf_simulator_world <월드.yaml> --picture out.png` 가 창 없이 돌린다. 길이 m, 각도 rad, 무게 kg, 시간 s. 모르는 칸이 있으면 파일 · 칸 · 아는 이름을 말하고 멈춘다.

| 파일 | 담는 것 | 읽기 |
|---|---|---|
| 월드 | `gravity`, `seed`, `ground`, `lighting`, `objects`, `robots`, `one_of` | `WorldConfig::load` |
| 물건 | 물건 하나, `extends` 로 부른다 | `ObjectConfig::load` |
| 로봇 | 로봇 하나: `urdf` 와 움직이는 법. `extends` 로 쓴다 ([아래](#로봇-robots)) | `RobotConfig::load` |
| 물성 | `ground`, `objects`, `robots`: 재서 얻은 값, 월드의 값을 덮는다 (`--physics`) | `PhysicsConfig::load` |

```yaml
seed: 7
ground: {friction: 0.6}
objects:
  desk: {extends: package://srf_simulator/objects/desk.yaml, pose: {x: 2.0}}
  can_1: {extends: package://srf_simulator/objects/coca_cola_can.yaml, pose: {x: 0.5, yaw: 0.3}, friction: 0.35}
  can_2: {extends: package://srf_simulator/objects/coca_cola_can_crushed.yaml}
```

경로 (`extends` · `mesh` · `texture` · `urdf` · `srdf`): `./x` 와 `../x` 는 그것을 적은 파일 기준, 앞에 아무것도 없는 `x/y` 는 앱의 base 폴더 기준 ([srf-engine](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README_KO.md#설정-파일의-경로)), `package://<이름>/…` 는 그 package 기준이다. `extends` 는 파일을 물려받는다. 다른 칸만 적는다. `이름: null` 은 물려받은 물건을 뺀다. `srf_simulator_world --objects` 가 물건 파일의 목록을 보인다. 만들어 둔 월드는 `data/worlds/` 에 있다: `arena`, `blue-maze`, `blue-maze-2`, `brick-room`, `cabinet`, `classroom`, `coworking`, `maze`, `office`, `recycling-facility`, `recycling-plant`, `room`, `town`. 코드에서는 `World world(WorldConfig::load("package://srf_simulator/worlds/office.yaml", with_simulator_package({})));`

## 물건

| 칸 | 뜻 |
|---|---|
| `body_type` | `static` (고정) 이나 `dynamic` (밀리고 집힌다. `mass` 가 있어야 한다) |
| `pose` | 밑면 가운데의 `x`, `y`, `z`, `roll`, `pitch`, `yaw`. 부모 기준. `static` 은 `yaw` 로만 돌린다 |
| `shape` … | 모양 하나: `box` (`size`), `cylinder` · `capsule` (`radius`, `height`), `sphere` (`radius`), `mesh` (`mesh`; 그리기만) |
| `scale` | 크기 배율 (보통 1). 안의 모든 것에 미친다: 부품, 조명, 안의 물건 (`objects`) 과 그 자리, `prismatic` 관절이 가는 거리. 안에 또 적은 `scale` 은 곱해진다. `mass` (kg) · 빠르기 · `soft` · `path` 는 적힌 그대로다. `urdf` 물건에는 못 적는다 |
| `parts` | 이름을 붙인 여러 모양, 저마다 `pose` 와 `scale` |
| `one_of` | 다른 모양들. `seed` 가 하나를 고른다 (아래) |
| `seed` | 어느 모양인가: 0 = 적힌 그대로, 1, 2, … = `one_of` 의 차례. `one_of` 가 있을 때만 |
| `soft` | 로봇이 누르면 눌린다 (아래). `joint` 없는 `dynamic` 에만. 안 적으면 단단하다 |
| `limp` | 접히고 구겨진다 (비닐 · 종이, [아래](#무른-물건-limp)). `joint` 없는 `dynamic` 에만, `soft` 와는 같이 못 적는다. 보이는 `mesh` 가 있어야 한다 |
| `objects` | 안의 물건들. 이름은 `부모/자식` |
| `joint` | 부모에 어떻게 붙나: `type` (`fixed`, `revolute`, `continuous`, `prismatic`), `axis`, `limit`, `damping`, `friction`, `position`, `stiffness` (`position` 으로 되돌리는 용수철: 저절로 닫히는 문), `walk` ([`path`](#스스로-움직이는-물건-path) 참고) |
| `articulated` | `false` 면 이 물건 안의 관절을 모두 그 자리에 굳힌다: 몸 하나가 되어 계산이 빠르다. 의자가 많은 월드에서 쓴다 |
| `animation` | 키프레임을 따라 스스로 움직인다. 말은 CSS 와 같다 ([아래](#애니메이션-animation)). 움직이는 관절로 붙은 물건이나 세상 바로 아래의 `dynamic` 에만, `path` · `belt` · `soft` 와는 같이 못 적는다 |
| `path` | `points` 를 따라 스스로 간다 (아래). 세상 바로 아래의 `dynamic` 에만, `soft` 와는 같이 못 적는다 |
| `belt` | 윗면이 +x 로 흐르며 위에 놓인 것을 마찰로 나른다: `speed` (m/s, 음수 = 거꾸로), `recycle`. 부모에 x 방향 `prismatic` 관절로 단 물건에 적는다 |
| `about` | `source`, `license`: 가져온 모델의 출처와 라이선스. 적어 두기만 하고 쓰지 않는다 |
| `urdf` | URDF 의 link 와 joint. 그때 `objects` 는 link 이름으로 값을 덮는다. 그 안의 `package://` 는 앱의 `packages`, URDF 가 든 패키지, 이 라이브러리의 로봇에서 찾는다 |

모양 하나에 크기 말고 적는 칸: `color`, `texture`, `texture_size` (m), `gloss`, `roughness`, `metallic`, `opacity`, `contrast`, `emission`, 그리고

| 칸 | 뜻 |
|---|---|
| `collides` | `false`: 아무것도 안 닿는다. `mesh` 는 늘 안 닿는다 |
| `visible` | `false`: 물리와 센서만 안다 |
| `sensed` | `false`: 라이다와 깊이 광선이 지나간다 |
| `scanned` | `mesh` 에 `true`: 광선이 부딪히는 모양이 아니라 메시 그대로를 맞는다 |
| `density` | 물건의 무게를 부품끼리 나누는 비 (보통 1) |
| `overhead` | `true`: 방을 위에서 볼 때 숨긴다 (천장 · 조명) |

### 물성

안 적은 칸은 코드의 값 그대로다.

| 칸 | 뜻 |
|---|---|
| `mass` | kg |
| `friction` | 미끄럼, 닿는 모든 것과. 적은 쪽이 안 적은 쪽을 이기고, 둘 다 적었으면 큰 값. 로봇 그리퍼만 빼고 |
| `grip_friction` | 그리퍼 패드와의 미끄럼 |
| `grip_stiffness` | N/m, 그리퍼 패드 사이에서 얼마나 단단한가: 닿는 점마다 1 m 파일 때의 힘. 안 적으면 깊이가 무게를 따라간다: 몇 g 짜리에는 손가락이 몇 cm 씩 파고든다. `soft` 물건에는 듣지 않는다 |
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

## 로봇 (`robots`)

```yaml
robots:
  pak: {extends: package://srf_simulator/robots/turtlebot3_manipulation.yaml, pose: {x: 0.7, y: 0.7}}
```

로봇은 파일 하나이고, `objects` 가 아니라 `robots` 에 놓는다. 이름은 App 의 이름이다. 같은 월드의 물건은 그 이름을 쓸 수 없다.

| 칸 | 뜻 |
|---|---|
| `urdf` | 꼭 있어야 한다. 모양, 크기, 무게, 관절 한계가 여기서 온다 |
| `pose` | 서 있는 자리. `x`, `y`, `yaw` 만 |
| `objects` | URDF 의 link 에 덮는 값, 이름으로 (`mass`, `friction`, `joint` …) |
| `body` | 몸 전체의 `link`, `radius`, `height`, `center_of_mass`, `friction`, `joint_damping`, `joint_armature` |
| `drive`, `arm`, `legs`, `fly` | 두 바퀴, 팔, 다리로 서는 몸, 날기. 하나는 있어야 한다. `legs` 는 `arm` 과 같은 칸에 온몸의 관절을 적고 다른 것과 같이 적지 않는다: 몸이 바닥에 고정되지 않는다. 서는 자세는 `objects: {<link>: {joint: {position: 0.9}}}` |
| `drive.tire` | `{elasticity, thickness}`: 바퀴마다 두른 고무의 탄성 (MPa) 과 두께 (m). 얼마나 눌리는지, 닿은 길이, 그 안의 압력은 바퀴에 실린 무게와 URDF 의 원통 크기에서 저절로 나온다. 더 실린 쪽이 더 눌린다: 몸이 기울고, 돌 때 바깥 바퀴로 무게가 옮겨가고, 눌린 바퀴는 한 바퀴에 덜 간다. 고무는 2 – 5, 스펀지는 0.03 – 0.3 (어림). 4 mm 고무를 두른 TurtleBot 은 0.1 mm 만 눌린다. 안 적으면 딱딱하다. 옆으로 휘는 것 · 열 · 공기압은 없다 |
| `lidar`, `imu` | 센서: 달린 link, 주기, 재는 거리 |
| `noise` | 로봇을 `noisy` 로 만들었을 때만 |
| `command_delay`, `status_delay`, `current_ratio` | s, s: 명령이 닿기까지와 잰 값이 돌아오기까지. 모터가 전류로 셈한 것보다 몇 배의 힘을 내나 |

내 로봇: [`data/robots`](../data/robots/README_KO.md) 에서 가장 가까운 파일을 복사해 `urdf` 와 값을 고친다. 물성 파일도 똑같이 덮는다: `robots: {pak: {objects: {base_link: {mass: 1.9}}, command_delay: 0.03}}`. 이름은 로봇의 이름이거나 물려받은 파일의 이름이다.

## 애니메이션 (`animation`)

```yaml
fan:                                       # 관절로 붙은 물건: 키프레임은 숫자 하나 (rad · m)
  joint: {type: continuous, axis: [0, 0, 1]}
  animation: {duration: 1, iteration_count: infinite, timing_function: linear, keyframes: {from: 0, to: 6.2832}}
lift:                                      # 세상 바로 아래의 물건: pose 에서 얼마나 옮기나
  animation: {duration: 4, iteration_count: 3, direction: alternate, fill_mode: both, keyframes: {from: {z: 0}, 60%: {z: 0.5}, to: {z: 0.5, yaw: 1.57}}}
```

칸 · 값 · 안 적었을 때의 값은 CSS 의 `animation-…` 과 뜻이 같다. 칸 이름의 `-` 는 `_` 로 적는다.

| 칸 | 값 (맨 앞이 안 적었을 때) |
|---|---|
| `keyframes` | `from`, `to`, `40%`. 관절로 붙은 물건은 숫자 하나씩 (`{position: 숫자}` 와 같다), 아니면 `x`, `y`, `z` (m), `roll`, `pitch`, `yaw` (rad). `from` · `to` 에서 안 적은 것은 파일에 적힌 자리다 |
| `duration`, `delay` | 초. 1 과 0. 음수 `delay` 는 도중에서 시작한다 |
| `iteration_count` | 1, 0 부터의 숫자 (2.5 도 된다), `infinite` |
| `direction` | `normal`, `reverse`, `alternate`, `alternate-reverse` |
| `timing_function` | `ease`, `linear`, `ease-in`, `ease-out`, `ease-in-out`, `step-end` (있다가 한 번에), `cubic-bezier(x1, y1, x2, y2)` (y 가 0 아래나 1 위면 뺐다 가거나 넘었다 온다). 키프레임 둘 사이마다. 키프레임에 따로 적으면 거기서 다음 키까지 쓴다: `50%: {x: 1, timing_function: linear}`, 관절로 붙은 물건은 `50%: {position: 1.2, timing_function: linear}` |
| `fill_mode` | `none`, `forwards`, `backwards`, `both` |
| `play_state` | `running`, `paused` |

힘으로 가는 것이 아니라 정해진 대로 간다: 남을 밀고 싣지만 저는 막히지 않는다. `fill_mode` 가 붙잡지 않는 동안 (기다리는 동안과 다 돈 뒤) 은 물리에 맡긴다: 관절은 풀리고 물건은 떨어진다. CSS 의 한 줄 적기 (`animation: 3s ease-in …`) 는 읽지 않는다.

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

빠르기는 `objects/` 의 파일에, 점은 월드 파일에 적을 수 있다. 힘으로 가는 것이 아니라 정해진 대로 간다: 앞의 것을 밀고 저는 밀리지 않는다. 다만 무엇이 다른 것과의 사이에 1 cm 넘게 끼이면 선다. 시뮬레이션 시각으로만 가므로 다시 돌리면 똑같다. 안의 관절이 따라 움직일 수 있다: `walk: {distance: 1.44, positions: […]}` 은 1.44 m 갈 때마다 자리들을 한 바퀴 돈다. 서 있는 동안은 그 물건에 [`animation`](#애니메이션-animation) 이 있으면 그것이 관절을 움직인다. `worker.yaml` 이 팔다리를 젓고 `forklift.yaml` 이 바퀴를 굴리는 것이 이것이다. 작업자의 발이 몸을 받치는 것은 아니다.

`conveyor.yaml` 은 `belt` 로 나른다. `objects: {belt: {belt: {recycle: true}}}` 를 적으면 끝까지 간 것을 한 걸음에 처음 자리로 되돌린다 (로봇이 닿아 있거나 0.5 초 안에 닿았던 것은 두고).

점을 안 적은 `worker.yaml` 은 서 있다. `worker_sort.yaml` 은 두 손을 번갈아 뻗는 시늉을 하고 (집지는 않는다) `worker_step.yaml` 은 한 발 내디딘 채 서 있다. 상표 없는 음료는 `plain_can.yaml` · `plain_bottle.yaml` · `plain_carton.yaml` 이고 저마다 `_crushed` 가 있다.

움직이는 물건의 진짜 자리는 `World::objects()` 에서 읽는다. 라이브러리가 내는 토픽은 없다.

## 눌리는 물건 (`soft`)

```yaml
can: {extends: package://srf_simulator/objects/coca_cola_can_soft.yaml}                  # 값이 그 파일에 있다
bottle: {extends: package://srf_simulator/objects/pokemon_soda_bottle_soft.yaml, soft: {yield: 0.004}}
```

| 칸 | 뜻 | 캔 | 빈 병 | 팩 |
|---|---|---|---|---|
| `stiffness` | N/m, 껍질 모서리 하나의 용수철 | 2800 | 700 | 680 |
| `core` | 끝까지 눌린 굵기 / 처음 굵기 | 0.92 | 0.85 | 0.85 |
| `yield` | m, 이보다 눌리면 자국이 남는다 | 0.0015 | 0.008 | 0.002 |
| `residue` | 반대쪽에서 펴도 남는, 가장 깊던 자국의 몫, 0 – 1. 안 적으면 다 펼 수 있다 | | | |

- 이 값은 `coca_cola_can_soft.yaml`, `pokemon_soda_bottle_soft.yaml`, `emong_carton_choco_soft.yaml` 에 있다. 그리퍼가 쥘 수 있게 고른 어림이다. 다른 물건에는 `stiffness`, `core`, `yield` 를 적는다.
- 껍질은 로봇과만 닿는다. 바닥과 다른 물건에는 단단한 모양이 닿는다. 옆으로 (물건의 x · y) 만 눌리고 높이로는 안 눌린다: 캔을 위에서 밟아도 그대로다.
- 모서리 하나에 `stiffness` × `yield` (캔은 4.2 N) 를 넘으면 자국이 `core` 까지 계속 깊어진다.
- `grip_friction: 0.5` 를 적으면 캔 · 병 · 팩이 누른 힘의 0.49 – 0.55 배에서 미끄러진다 (높이의 35 – 70 %, 5 – 15 N). 불룩한 자리를 살짝 (5 N) 쥔 빈 병만 0.83 까지 버틴다.
- 눌리는 물건은 시간이 든다: 눌리는 캔 1 · 4 · 12 개일 때 2 ms 걸음 하나가 0.3 · 1.0 · 1.8 ms.
- 0.1 rad 기운 로봇의 판 위에 세우면 눌리는 물건은 넘어진다. 단단한 것은 선다.
- 자국은 저장되지 않는다. 읽은 월드의 물건은 멀쩡한 모습으로 시작한다.
- 코드에서는 `Solid` 를 물려받은 클래스가 `kept_after(press)` (남는 만큼), `dented(part)` (그리는 모양) 를 덮는다.

## 무른 물건 (`limp`)

| 칸 | 뜻 | 안 적으면 |
|---|---|---|
| `cell` | m, 접힌 금 사이의 조각 하나. 손가락 사이에 셋은 들어가야 얇은 장이 솟는다. 0.005 이상 | 0.028 |
| `stiffness` | N·m/rad, 접힌 금 하나의 용수철 | 0.002 |

- 보이는 `shape: mesh` 부품이 있어야 한다 (`one_of` 의 모양마다).
- 보이는 메시를 타원체로 덮고 약한 볼 관절로 잇는다. 그리는 메시도 같이 휜다. 세상과 닿는 것은 부딪히는 부품이 아니라 이 조각이다.
- 관절은 그리퍼가 가까울 때만 있다 (손가락의 몸이 10 cm 안, 떠난 뒤 0.5 초까지). 아니면 마지막 모양 그대로 한 몸이다: 구김이 남고, 단단한 것만큼만 든다.
- 값은 어림이다. 종이 한 장 (0.0003 쯤) 과 비닐은 보통 값보다 무르다. 0.0005 아래면 2 ms 걸음에서 흔들린다.
- 손은 가운데를 쥔다고 본다: 얇은 장은 거기만 조각이 잘고 이웃과 모두 이어진다. 바깥은 금을 따라 벌어질 수 있다.
- 손끝이 조각을 지나거나 조각 사이로 빠질 수 있다. 진짜 비닐에서는 안 될 일이다. `Solid::pierced(from, to)` 가 선 (손가락의 심) 이 조각의 가운데나 이웃한 두 조각을 이은 선을 지나는지 알려 준다: 그렇게 집은 것은 세지 않는다. 그려진 겉으로는 가르지 않는다: 깊이 누르는 손가락을 다 따라오지 못한다.
- 조각은 물건이 그려진 데까지 닿는다. `cell` 의 1.5 배보다 낮은 것은 한 겹으로 덮는다: 뭉치의 조각은 뭉치만큼 높지만, 한 장 (메시가 감싼 부피로 안다) 은 주름져도 6 mm 로 얇아서 가장 높은 주름은 닿지 않는다. 조각을 주름만큼 높이면 마찰 0.01 에서도 손에 들린다.
- 손보다 넓은 주름진 한 장을 50 번씩 집으면 마찰 1.0 에서 25 번, 0.6 에서 17 번, 0.3 에서 13 번 들리고 0.01 에서는 한 번도 안 들린다.
- 구겨진 뭉치는 거의 빈 곳이라 닫히는 손에 납작해진다: 손이 힘껏 쥐면 (손가락마다 45 N, 35 kPa 쯤) 10 분의 1 이 찰 때까지 (무게 / 900 kg/m³), 처음에는 거의 안 버티고 끝에서 가파르게 버틴다. 조각 두께의 70 % 까지만 눌린다: 더 눌리면 손가락이 조각의 가운데를 지나 버린다. 가벼운 비닐봉지는 1–3 cm 로 남고, 크기가 같아도 다섯 배 무거운 종이 뭉치는 거의 안 눌린다. 10 분의 1 은 다른 막을 잰 값에서 어림한 것이다: 12.5 µm 마일러는 피스톤 아래 35 kPa 에서 15 % ([Matan 2002](https://arxiv.org/abs/cond-mat/0111095) 그림 3), 구긴 종이는 9 % 쯤 ([arXiv 1602.00562](https://arxiv.org/abs/1602.00562) 그림 2, 힘을 뭉치의 단면으로 나누고 종이를 3 GPa 로 침). 둘 다 그림에서 눈으로 읽었다. 비닐봉지를 직접 잰 값은 못 찾았다. 어림값을 모델에 넣었으니, 손이 벌어진 폭이 어림과 비슷한 것은 검증이 아니다. 손을 펴면 되돌아온다. 진짜 비닐은 더 납작한 채로 남는다.
- 무른 모양 15 가지를 360 번 집어 뚫지 않고 든 것: 마찰 0.6 에서 263, 0.3 에서 226, 0.01 에서 109, 0.001 에서 7 번. 0.01 에서도 손은 0.9 N 을 붙들어 봉투의 무게보다 크다. 마찰이 못 버티는 것은 0.001 부터다. 이 1440 번 가운데 2 번은 물리가 튀었다 (뭉치가 눌리기 전에도 같았다).
- 무른 것끼리는 안 부딪힌다. 읽은 월드의 물건은 구겨지지 않은 채로 시작한다.

## 모양 여럿 (`one_of`) 과 `seed`

```yaml
# data/objects/coca_cola_can.yaml
parts:                                  # 물건 그대로: seed 0
  body:  {shape: mesh, mesh: ./meshes/coca_cola_can/body.obj, texture: ../textures/coca_cola_250ml_wrap.jpg}
  solid: {shape: cylinder, radius: 0.02625, height: 0.133, visible: false}
one_of:                                 # 다른 모양들: 위의 물건에서 다른 칸만
  shape_2: {parts: {body: {mesh: ./meshes/coca_cola_can/body_dented_1.obj, pose: {yaw: 1.87}}}}   # seed 1
  shape_3: {parts: {body: null, bag: {shape: box, size: [0.1, 0.1, 0.1]}}}                      # seed 2: null 은 부품을 뺀다
```

- **`seed: 0` 은 적힌 물건 그대로, 1 은 `one_of` 의 첫째, 2 는 둘째다.** 더 큰 수는 처음부터 다시 센다: 1 + 개수로 나눈 나머지.
- **물건이 쓰는 seed**: 제 `seed`. 없으면 월드의 `seed` 와 제 이름에서 얻은 수 — 한 월드의 캔끼리 다르고, 이름을 바꾸면 모습도 바뀐다. 월드에도 `seed` 가 없으면 0. 아무 데도 `seed` 를 안 적은 월드는 모든 물건이 적힌 그대로 보인다.
- 월드의 seed 는 모양을 고르고, 월드에 배치가 있으면 배치도 고른다 (다음 절). 크기 · 무게 · 문이 열린 각은 파일에 적힌 그대로다. 로봇에는 `one_of` 가 없다: 로봇의 seed 는 잡음에 쓴다.
- 모양마다 다를 수 있는 것은 `parts`, `lights`, `contact_shadow`, `animation`, `objects` 이다. 어떤 모양은 움직이고 어떤 모양은 서 있게 할 수 있다 (`animation: null`). `scale` · 무게 · 그 물건 자신의 관절은 모든 모양이 같다.
- 한 칸의 `objects` 는 그 모양에서만 안의 물건을 바꾼다. 이것도 물려받는다: 다른 칸만 적고 (길이 · 관절 · 한계 · 움직임 · 무게 …), `null` 은 빼고, 새 이름은 더한다.

```yaml
one_of:
  long:  {objects: {drawer: {parts: {box: {size: [0.8, 0.4, 0.1]}}, joint: {limit: {upper: 0.6}}, animation: {keyframes: {50%: 0.5}}}}}
  still: {objects: {drawer: {animation: null}, lamp: null}}
```
- 다른 모양에는 `shape` · `parts` · `lights` · `contact_shadow` 만 적는다. 무게와 물성은 모양이 달라도 같다.
- `one_of` 가 있는 물건 안에 바로 적은 물건은 그 번호를 같이 쓴다: 의자의 조각끼리 크기와 색이 맞는다. 자기 `extends` 가 있는 것 (탁자 위의 캔) 은 저마다 다르다.
- `seed` 는 0 – 4294967295 의 정수나 `random` 이다. `random` 은 켤 때 한 번 뽑아 로그에 적고, 저장한 월드에는 그 숫자가 적힌다.
- 물려받는 쪽은 `parts` 로 모든 모양을 한꺼번에 바꾸고, `one_of` 에 이름을 더하고, `이름: null` 로 뺀다. `plain_can.yaml` 은 그림만 바꾼 예다.
- `srf_simulator_world <월드.yaml> --seed <숫자>|random` 이 파일의 seed 를 이긴다. 코드에서는 `World(config)` 앞에 `config.seed = Seed{7};`.
- `mesh` 는 그리기만 한다. 부딪히는 모양 (`visible: false` 인 상자 · 원기둥) 을 하나는 적는다.

## 월드의 배치 여럿

월드 파일의 `one_of` 도 물건의 것과 같다: 한 칸이 그 월드에서 적은 것만 바꾼 배치이고, `null` 은 물건을 빼고, `seed` 가 같은 셈으로 하나를 고른다.

```yaml
seed: 1                                    # 0 이나 없음 = 적힌 그대로, 1 = layout_2, 2 = layout_3
objects:
  box: {extends: package://srf_simulator/objects/cardboard_box.yaml, pose: {x: 1}}
  chair: {extends: package://srf_simulator/objects/office_chair.yaml}
one_of:
  layout_2: {objects: {box: {pose: {x: 2, yaw: 1.57}}, chair: null}}     # 상자가 다른 곳에, 의자는 없다
  layout_3: {objects: {stool: {extends: package://srf_simulator/objects/stool.yaml, pose: {y: 1}}}, lighting: {key: 0.2}}
```

배치에는 `objects`, `ground`, `lighting` 과 로봇의 다른 자리 (`robots: {pak: {pose: {x: 2}}}`) 를 적는다. 중력과 로봇의 다른 것은 모든 배치가 같다. 같은 seed 로 물건의 모양도 고르므로, 제 `seed` 가 없는 물건은 배치가 바뀌면 모양도 바뀔 수 있다. 도는 월드를 저장하면 그때 돌던 배치만 적힌다.

## 저장

`save` 는 모두 적고, `save_changes` 는 `extends` 와 다른 칸만 적는다. 저장은 연 파일의 글에서 시작하므로 주석과 한 줄 맵이 남는다. 맨 위에 `extends` 가 있는 파일을 `save` 하면 다 풀어 새로 쓰고, 그 주석은 안 남는다.
