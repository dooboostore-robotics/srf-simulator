#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 둘레 울타리 · 생울타리 (고정, 길이가 x): 잎 그림 (leaves) 을 씌운 벽. 높이 40 cm 가 기본 — 부딪힌다.
//   모양 4 가지 (seed): 곧은 벽 · 가운데가 빈 벽 (문 자리 둘) · 공 모양 덩이 얹은 벽 · 높이가 들쭉날쭉한 벽. 꽃 (흰 · 분홍 · 노랑) 은 seed 로 더해진다
class Hedge final : public Solid {
 public:
  explicit Hedge(double length = 11.7, double height = 0.4, double thickness = 0.1, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "hedge"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double height, double thickness, unsigned seed);
};

}  // namespace srf_simulator
