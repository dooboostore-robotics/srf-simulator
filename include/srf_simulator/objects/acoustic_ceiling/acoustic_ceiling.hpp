#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 흰 흡음 천장판 (눈에만 보인다, 카메라가 위에서 내려다보면 숨는다). seed 로 타일 크기 (0.3 · 0.6 · 0.6×1.2 · 0.9) 와 짜임 (평평 · 내려온 가장자리) 이 다르다
class AcousticCeiling final : public Solid {
 public:
  explicit AcousticCeiling(double width = 22.0, double depth = 14.0, double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "acoustic_ceiling"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double level, unsigned seed);
};

}  // namespace srf_simulator
