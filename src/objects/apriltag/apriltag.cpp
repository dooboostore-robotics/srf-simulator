#include "srf_simulator/objects/apriltag/apriltag.hpp"

namespace srf_simulator {

AprilTag::AprilTag(int id, double size, double center_z) : Solid({plate(id, size, 0.0, 0.0, center_z, 0.0)}, 0.0) {
  contact_shadow_ = ContactShadow::None;
}

SolidPart AprilTag::plate(int id, double size, double x, double y, double z, double yaw) {
  // 인쇄한 종이: 무광 (반사가 있으면 검출이 흔들린다)
  return mesh_part(image_quad(size, size), x, y, z, {1, 1, 1}, yaw).with({"apriltag_36h11_" + std::to_string(id) + ".png", 1.0, 0.0}).rough(roughness::kPaper);
}

}  // namespace srf_simulator
