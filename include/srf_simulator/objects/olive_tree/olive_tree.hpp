#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 실내 올리브 나무: 휘어 올라가는 줄기 · 가지 (관) + 울퉁불퉁한 잎 덩어리 여럿 (seed 로 모양이 다르다)
class OliveTree final : public Solid {
 public:
  explicit OliveTree(unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "olive_tree"; }

 private:
  static std::vector<SolidPart> make_parts(unsigned seed);
};

}  // namespace srf_simulator
