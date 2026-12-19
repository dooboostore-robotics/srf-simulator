#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 책상 줄 위에 매단 긴 LED 펜던트 조명: 와이어 둘 · 둥근 알루미늄 몸통 · 아래 빛나는 확산판, 아래로 빛을 낸다 (길이 x). seed 로 높이 · 기울기가 조금 다르고 가끔 꺼져 있다 (천장)
class PendantLight final : public Solid {
 public:
  explicit PendantLight(double length = 1.6, double level = 2.9, double hang = 0.8, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "pendant_light"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double level, double hang, unsigned seed);
};

}  // namespace srf_simulator
