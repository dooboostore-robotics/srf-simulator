#pragma once
// GPU 로 장면을 그리는 면: Qt RHI (QRhiWidget) 가 플랫폼에 맞는 API 를 고른다 — macOS Metal · Windows D3D11/12 · Linux OpenGL/Vulkan.
//   SRF_SIM_RHI=metal|vulkan|d3d11|d3d12|opengl 로 API 를 고를 수 있다. 렌더링이 실패하면 renderFailed 가 나가고 SimulatorView 가 CPU (QPainter) 로 내려간다.
#include <QRhiWidget>

#include <memory>

namespace srf_simulator {

struct GpuScene;

class GpuSurface final : public QRhiWidget {
  Q_OBJECT

 public:
  GpuSurface(const GpuScene& scene, QWidget* parent);
  ~GpuSurface() override;

  void initialize(QRhiCommandBuffer* cb) override;
  void render(QRhiCommandBuffer* cb) override;
  void releaseResources() override;

 private:
  struct Resources;
  const GpuScene& scene_;
  std::unique_ptr<Resources> res_;
};

}  // namespace srf_simulator
