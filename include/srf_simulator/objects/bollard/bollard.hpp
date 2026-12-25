#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 볼라드 (지게차를 막는 쇠 말뚝): 노랑 칠 + 검정 띠, 밑판과 앵커 볼트. seed 로 받은 자국 · 기움이 다르다
class Bollard final : public Solid {
 public:
  explicit Bollard(double radius = 0.057, double height = 0.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "bollard"; }

 private:
  static std::vector<SolidPart> make_parts(double radius, double height, unsigned seed);
};

}  // namespace srf_simulator
