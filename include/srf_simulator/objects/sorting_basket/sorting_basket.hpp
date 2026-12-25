#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 분류 바구니 (얕은 플라스틱 상자): 벌어진 벽 · 둘레 테 · 세로 리브 · 손잡이 구멍 · 안이 비어 담긴다. 색은 color. seed 로 바랜 색 · 긁힌 자국이 다르다
class SortingBasket final : public Solid {
 public:
  explicit SortingBasket(double length = 0.4, double width = 0.3, double height = 0.15, std::array<double, 3> color = {0.05, 0.16, 0.42}, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "sorting_basket"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double width, double height, std::array<double, 3> color, unsigned seed);
};

}  // namespace srf_simulator
