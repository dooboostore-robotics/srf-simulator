#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 흰 원기둥 (칠한 콘크리트): 아래 걸레받이 띠. seed 로 아래쪽 긁힘 · 벗겨진 칠 · 얼룩이 다르다
class WhiteColumn final : public Solid {
 public:
  explicit WhiteColumn(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "white_column"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
