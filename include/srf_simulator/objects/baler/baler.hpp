#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 세로 압축기: 문 두 짝과 걸쇠, 위의 유압 실린더 · 펌프 · 호스, 옆의 조작반 (비상 정지 · 표시등), 바닥 둘레의 빗금. 앞이 −x. 고정. seed 로 칠 · 창살 · 자국이 다르다
class Baler final : public Solid {
 public:
  explicit Baler(double side = 2.5, double height = 3.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "baler"; }

 private:
  static std::vector<SolidPart> make_parts(double side, double height, unsigned seed);
};

}  // namespace srf_simulator
