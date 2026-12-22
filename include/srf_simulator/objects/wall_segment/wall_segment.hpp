#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 벽 조각 (고정, 칠한 미장): 길이가 x. seed 로 아래쪽 칠이 벗겨진 자리 · 의자 · 카트에 긁힌 자국 · 얼룩이 다르다 (양쪽 면)
//   waviness (m): 면의 굴곡 크기 (wall_waviness.hpp, 실제 벽 = WallWaviness::kFinishedWall). 0 = 평면. 카메라 · 라이다는 굴곡진 면을 보고, 충돌은 곧은 상자다
class WallSegment final : public Solid {
 public:
  explicit WallSegment(double length = 1.0, double thickness = 0.1, double wall_height = 2.6, std::array<double, 3> wall_color = {0.85, 0.84, 0.8},
                       unsigned seed = 0, double waviness = 0.0);
  [[nodiscard]] std::string kind() const override { return "wall_segment"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double thickness, double wall_height, std::array<double, 3> wall_color, unsigned seed);
  static std::vector<SolidPart> bend_parts(std::vector<SolidPart> parts, double length, double thickness, double waviness, unsigned seed);
};

}  // namespace srf_simulator
