#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 곡선 벤치 책상 (사진): 한 판으로 이어진 둥근 모서리 곡선 상판 + 일정 간격 A자 다리. 호의 원점이 오브젝트 자리, 반지름 radius, 각 from ~ to (도)
class ArcDesk final : public Solid {
 public:
  explicit ArcDesk(double radius = 5.0, double from_deg = 25.0, double to_deg = 155.0, double depth = 0.8, unsigned seed = 0);
  // 이 seed 의 다리 (막은 판) 가 선 각 (rad, 호 위): 책상 밑에 다른 물건을 놓을 때 비켜 놓는다
  [[nodiscard]] static std::vector<double> leg_angles(double radius, double from_deg, double to_deg, unsigned seed);
  [[nodiscard]] std::string kind() const override { return "arc_desk"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double from_deg, double to_deg, double depth, unsigned seed);
};

}  // namespace srf_simulator
