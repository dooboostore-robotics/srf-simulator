#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 마대 (톤백): 짠 폴리프로필렌 자루에 재활용품이 가득, 위로 수북이 솟고 네 귀에 멜빵. 앞 (+x) 과 뒤에 글씨. seed 로 배부름 · 기움 · 내용물 · 때가 다르다
class JumboBag final : public Solid {
 public:
  explicit JumboBag(double side = 0.95, double height = 0.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "jumbo_bag"; }

 private:
  static std::vector<SolidPart> make_parts(double side, double height, unsigned seed);
};

}  // namespace srf_simulator
