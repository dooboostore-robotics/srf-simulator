#pragma once
// 월드가 렌더 장면을 내놓는 자리: 카메라 시뮬 (하드웨어 레포 sim/) 과 진실 화면이 같은 장면을 그린다.
//   월드 (World 를 상속한 것) 가 구현한다. 로봇 자신은 카메라 시뮬이 URDF 메시로 더한다.
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator::render {

class SceneSource {
 public:
  virtual ~SceneSource() = default;
  // 지금 장면의 렌더 인스턴스를 out 에 더한다 (시뮬레이션 스레드). truth = 진실 화면용 (센서에 안 보이는 표시도 넣어도 된다)
  virtual void add_render_instances(std::vector<Instance>& out, bool truth = false) const = 0;
};

// 물체가 보고한 화면 조각 (WorldObject::visuals) → 렌더 인스턴스. 그림은 visual.texture (파일 경로) 를 m 단위로 되풀이한다 (texture_size 한 장 = 그 크기).
//   id 는 모든 조각에 붙인다 (화면 편집에서 집는 번호, -1 = 집지 않음). overhead 가 있으면 천장 조각 (visual.overhead) 은 거기로 보낸다
void add_visual_instances(const std::vector<RobotVisual>& visuals, int id, std::vector<Instance>& out, std::vector<Instance>* overhead = nullptr);

// SceneSource 가 없는 일반 월드의 기본 장면: 벽 = 상자, 회색 바닥, 물체 = 보고한 화면 조각 (visuals) — 없으면 원기둥 (sides 0 은 뺀다).
//   로봇 (SimulatorRobot) 은 빼고 (로봇은 진실 몸 · URDF 메시로 따로 그린다). 물체 id = world.objects() 순번 + 1, 고정 물체 (is_static) 는 -1 (집지 않는다).
//   overhead 가 있으면 천장 조각은 거기로 (진실 화면이 위에서 내려다볼 때 숨긴다 — SharedScene::overhead)
void add_basic_world_instances(const World& world, std::vector<Instance>& out, std::vector<Instance>* overhead = nullptr);

}  // namespace srf_simulator::render
