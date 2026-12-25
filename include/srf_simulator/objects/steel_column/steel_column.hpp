#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 공장 기둥: 노랑 칠한 H 형강 + 밑판과 앵커 볼트, 아래 1 m 는 빗금 친 보호대. seed 로 칠 · 긁힌 자국 · H 의 방향이 다르다
class SteelColumn final : public Solid {
 public:
  explicit SteelColumn(double width = 0.35, double height = 6.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "steel_column"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double height, unsigned seed);
};

}  // namespace srf_simulator
