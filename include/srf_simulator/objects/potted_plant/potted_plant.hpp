#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 화분 식물: 둥근 토분 (회전체) + 울퉁불퉁한 잎 덩어리 여럿 (seed 로 개수 · 크기 · 모양) + 바닥에 떨어진 잎 몇 장 (밀면 움직인다)
class PottedPlant final : public Solid {
 public:
  explicit PottedPlant(double scale = 1.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "potted_plant"; }

 private:
  static std::vector<SolidPart> make_parts(double scale, unsigned seed);
};

}  // namespace srf_simulator
