#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 흰 기둥 (칠한 콘크리트): seed 로 단면 (둥근 · 여덟모 · 네모) · 아래 받침 (걸레받이 띠 · 받침 덩이 · 없음) · 위 주두 · 긁힘 · 벗겨진 칠이 다르다
class WhiteColumn final : public Solid {
 public:
  explicit WhiteColumn(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "white_column"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
