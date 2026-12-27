#pragma once
// 진실 화면 (GPU · CPU) 과 카메라가 같이 그리는 장면: 시뮬레이션 스레드가 렌더 인스턴스를 채우고 (보통 60 Hz), 화면 스레드가 복사해 그린다.
//   메시는 불변이라 복사가 싸다. 사람이 화면에서 장면을 고치면 edits 의 콜백을 부른다 (앱이 시뮬레이션 스레드로 보내 처리한다).
#include <array>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/snapshot.hpp"

class QPainter;

namespace srf_simulator {

// 화면에서 고칠 때 부르는 콜백 (GUI 스레드). 비어 있는 것은 그 편집을 하지 않는다. id = 렌더 인스턴스의 id (≥ 1)
struct SceneEdits {
  std::function<void(int id, double x, double y)> move;           // Ctrl+끌기: 바닥 위에서 옮긴다
  std::function<void(int id, double z, bool hold)> lift;          // Ctrl+Shift+끌기: 든다 (hold=false 로 놓는다)
  std::function<void(int id, double yaw)> rotate;                 // Ctrl+Alt+끌기: 끈 방향으로 돌린다
  std::function<void(int id, bool lying)> tip;                    // Ctrl+Alt+Shift+끌기: 눕히고 세운다
  std::function<void(int id)> remove;                             // Ctrl+오른쪽 클릭: 치운다
  std::function<void(double x, double y)> add;                    // Ctrl+빈 바닥 클릭: 새로 놓는다
  std::function<bool(int id)> liftable;                           // 들기 · 눕히기가 되는 물체인가 (비면 모두)
  // 편집기: select 를 주면 그냥 누르기로 고르고 (끌면 카메라), 이미 고른 물체는 Ctrl 없이도 끈다. 집는 것은 보이는 면 그대로 (id 를 준 것 모두, 고정 물체도)
  std::function<void(int id, const render::Vec3& at)> select;     // 누른 물체 (0 = 빈 곳) 와 누른 자리 (빈 곳이면 바닥)
  std::function<bool(int id)> grabs;                              // 몸을 끌면 움직이는가 (아니면 카메라가 돈다)
  // 고른 물체의 손잡이: 주면 화살표 셋 (x · y · z) · 고리 셋까지 (돌리기) · 네모 (크기) 를 그리고, 끌면 move · lift · turn · resize 를 부른다
  struct Handles {
    int id = 0;
    render::Vec3 at;
    std::array<std::optional<render::Vec3>, 3> axes;  // 고리의 축 (roll · pitch · yaw 차례, 길이 1). 없는 고리는 안 그린다
    std::optional<double> scale;  // 지금 크기 (배). 없으면 크기 손잡이도 없다
  };
  std::function<std::optional<Handles>()> handles;
  std::function<void(int id, int axis, double by)> turn;          // 고리: axes 의 순번과 잡은 때부터 돌린 각 (rad)
  std::function<void(int id, double by)> resize;                  // 크기 손잡이: 잡은 때의 몇 배
  std::function<void(QPainter&, const render::Camera&)> overlay;  // 화면 위에 더 그린다 (편집기의 뼈 · 관절)
  std::function<render::Vec3(int id)> place;                      // 물체의 자리: move · lift 의 값이 여기서 끈 만큼이 된다 (select 를 주면 이것도)
};

struct SharedScene {
  std::mutex mutex;
  std::vector<render::Instance> instances;
  std::vector<render::Instance> overhead;  // 천장 · 머리 위 조명: 화면 시점이 그 높이 (인스턴스 자리 z) 보다 위면 숨긴다 (위에서 방 안이 보이게)
  render::Lighting lighting;  // 장면의 빛 (월드마다 다르다: 사무실 · 분리수거장 …). 진실 화면이 쓴다 — 카메라 시뮬에도 같은 값을 주면 같아 보인다
  SceneEdits edits;          // 비어 있으면 편집 불가 (스크린샷 등)
  double next_wall = 0.0;    // 실시간 기준 — 배속과 무관하게 화면 갱신은 60 Hz 로 제한
  struct Look {
    render::Vec3 at;
    double distance = 2.6;
    std::optional<double> yaw = std::nullopt, pitch = std::nullopt;  // 보는 방향 (rad). 비면 지금 그대로
  };
  std::function<render::Camera()> camera;  // 화면의 지금 카메라 (화면이 채운다. GUI 스레드): 화소 ↔ 자리 (scene_pick.hpp)
  std::optional<Look> look;    // 화면이 다음에 그릴 때 여기를 본다 (한 번. mutex 로 지킨다)
  double view_distance = 2.6;  // 진실 화면이 처음 로봇을 보는 거리 (m) — 넓은 월드는 멀리서. 창을 만들기 전에 정한다
  // 조종 · 따라가기 대상 (GUI 스레드만 만진다). 여러 로봇이면 창 위쪽 메뉴에서 고른다 (SceneWindow::set_simulation)
  int robot = 0;           // 스냅샷 robots 의 순번 (따라가기 · 라이다 점)
  bool holonomic = false;  // 고른 로봇이 옆걸음 · 오르내림을 한다 (U/O · I/K 키)
  std::function<void(const srf_engine::msgs::Twist&)> teleop;  // 고른 로봇 App 으로 내는 키보드 조종. 비면 창의 노드 · teleop 토픽으로
  // 3D 자리에 적는 글 (예: 검출기의 3D 상자 종류) — GPU 화면만 그린다
  struct Label {
    render::Vec3 at;
    std::string text;
  };
  std::vector<Label> labels;
};

// 진실 화면이 따라가는 로봇 (scene.robot) — 스냅샷에 로봇 목록이 없으면 nullptr (그때는 snapshot.robot_pose · scan 을 쓴다)
inline const SnapshotRobot* followed_robot(const SharedScene& scene, const SimulatorSnapshot& snapshot) {
  if (scene.robot >= 0 && static_cast<std::size_t>(scene.robot) < snapshot.robots.size()) return &snapshot.robots[static_cast<std::size_t>(scene.robot)];
  return nullptr;
}

}  // namespace srf_simulator
