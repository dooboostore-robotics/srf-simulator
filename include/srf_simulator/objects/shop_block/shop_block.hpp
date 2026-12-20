#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 낮은 상가 (고정, 평지붕): 콘크리트 몸체 (색 · 콘크리트 그림 seed) + 앞 (+y) 쪽 가게 얼굴 — 모양 4 가지 (seed):
//   유리 진열창 + 줄무늬 차양 · 두 층 (위층 창 셋, 간판 위) · 셔터 내린 가게 (유리 없음) · 유리 진열창 + 무늬 없는 차양 + 옥상 실외기.
//   간판 (판 · 글자 덩이 셋 · 발광 상자) 과 그 색도 seed 로 다르다. 발자국은 width × depth 안.
class ShopBlock final : public Solid {
 public:
  explicit ShopBlock(double width = 1.4, double depth = 1.8, double height = 0.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "shop_block"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double height, unsigned seed);
};

}  // namespace srf_simulator
