#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// AprilTag (tag36h11) 판: 흰 여백까지 한 변 size, 지역 +x 를 본다 (판 가운데가 원점, 바닥에서 높이 center_z).
//   그림은 srf-simulator data/textures/apriltag_36h11_<id>.png (지금 30 · 31 · 32 — 분리수거 수거함 캔 · PET · 종이)
class AprilTag final : public Solid {
 public:
  explicit AprilTag(int id = 30, double size = 0.057, double center_z = 0.10);
  [[nodiscard]] std::string kind() const override { return "apriltag"; }

  // 다른 물건에 붙일 판 부품 (지역 (x, y, z) 가운데, yaw = 판이 보는 방향)
  static SolidPart plate(int id, double size, double x, double y, double z, double yaw);
};

}  // namespace srf_simulator
