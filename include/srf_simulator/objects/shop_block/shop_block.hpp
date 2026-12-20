#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 낮은 상가 (고정, 평지붕): 콘크리트 몸체 · 앞 (+y) 의 유리 진열창 · 빨강 줄무늬 차양 · 간판 (seed 로 색 · 글자 판 자리가 다르다).
class ShopBlock final : public Solid {
 public:
  explicit ShopBlock(double width = 1.4, double depth = 1.8, double height = 0.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "shop_block"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double height, unsigned seed);
};

}  // namespace srf_simulator
