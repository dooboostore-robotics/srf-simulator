#pragma once

#include <QObject>

#include <memory>

#include "srf_simulator/snapshot.hpp"
#include "srf_simulator/view/orbit_camera.hpp"
#include "srf_simulator/view/scene.hpp"

class QImage;
class QRect;
class QWidget;

namespace srf_simulator {

// GPU (Qt RHI: macOS Metal · Windows D3D11/12 · Linux Vulkan/OpenGL) 로 장면을 그린다. 깊이 버퍼 · 조명 · MSAA.
//   만들 수 없으면 (Qt 6.7 미만 · ShaderTools 없음 · SRF_SIM_RENDER=cpu) create() 가 nullptr 을 준다 — 뷰는 CpuRenderer 를 쓴다.
//   그리는 중에 실패하면 failed() 가 나간다 (뷰가 이 객체를 버리고 CPU 로 내려간다).
//   SRF_SIM_RHI=metal|vulkan|d3d11|d3d12|opengl 로 그래픽 API 를 고를 수 있다.
class GpuRenderer final : public QObject {
  Q_OBJECT

 public:
  static std::unique_ptr<GpuRenderer> create(QWidget* parent);
  ~GpuRenderer() override;

  void build(const OrbitCamera& camera, const Scene& scene, const SimulatorSnapshot* snapshot, bool show_scan);  // 이번 프레임 장면을 모은다
  void update();                                                                                               // 다시 그리라고 알린다
  void set_geometry(const QRect& rect);
  [[nodiscard]] QImage grab();

 signals:
  void failed();
  void frame_submitted();

 private:
  GpuRenderer();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace srf_simulator
