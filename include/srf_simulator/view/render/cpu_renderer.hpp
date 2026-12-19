#pragma once

#include "srf_simulator/snapshot.hpp"
#include "srf_simulator/view/orbit_camera.hpp"
#include "srf_simulator/view/scene.hpp"

class QPainter;

namespace srf_simulator {

// CPU (QPainter) 로 장면을 그린다. GPU 를 못 쓸 때의 대비책이자 SRF_SIM_RENDER=cpu 경로.
//   깊이 버퍼가 없어 면을 먼 것부터 그린다 (화가 알고리즘) — 서로 파고든 물체는 어긋나 보일 수 있다.
class CpuRenderer {
 public:
  void paint(QPainter& painter, const OrbitCamera& camera, const Scene& scene, const SimulatorSnapshot* snapshot, bool show_scan) const;
};

}  // namespace srf_simulator
