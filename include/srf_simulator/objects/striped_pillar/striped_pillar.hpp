#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 빨강 · 흰 줄무늬 기둥 (고정): 아래 받침 · 윗 뚜껑. 모양 4 가지 (seed): 둥근 기둥 (줄무늬 그림) · 띠를 따로 쌓은 둥근 기둥 (띠 폭이 seed 마다 다르다)
//   · 네모 기둥 (그림이 네 면) · 둥근 지붕 (돔) 달린 둥근 기둥. radius = 반지름 (발자국), 받침 · 뚜껑은 반지름 밖으로 조금
class StripedPillar final : public Solid {
 public:
  explicit StripedPillar(double radius = 0.08, double height = 0.5, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "striped_pillar"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double height, unsigned seed);
};

}  // namespace srf_simulator
