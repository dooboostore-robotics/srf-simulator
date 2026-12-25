#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 전동 지게차 (1.5 t 급): 차대 · 평형추 · 운전석 · 지붕 · 마스트. 앞이 +x, 원점 = 차대 바닥 가운데. seed 로 색 · 지붕 · 의자 · 경광등 · 뒷모습 · 뒤 길이가 다르고, height = 0 이면 높이도. 포크 (ForkliftForks) · 바퀴 (ForkliftWheel) 는 따로
class Forklift final : public Solid {
 public:
  explicit Forklift(double width = 1.1, double height = 0.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "forklift"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double height, unsigned seed);
};

// 포크 두 가닥 + 받침 틀 + 짐 등받이: 지게차의 마스트를 따라 오르내린다. 원점 = 포크 뒷면 아래, 앞이 +x. length = 포크 길이, spread = 두 가닥 가운데 사이. 0 = seed 가 고른다
class ForkliftForks final : public Solid {
 public:
  explicit ForkliftForks(double length = 0.0, double spread = 0.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "forklift_forks"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double spread, unsigned seed);
};

// 솔리드 타이어 + 휠. 축이 y, 원점 = 가운데, 휠의 얼굴이 +y
class ForkliftWheel final : public Solid {
 public:
  ForkliftWheel(double radius, double width);
  [[nodiscard]] std::string kind() const override { return "forklift_wheel"; }
};

}  // namespace srf_simulator
