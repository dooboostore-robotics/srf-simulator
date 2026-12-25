#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 분말 소화기 (3.3 kg, 흔한 크기): 빨간 통 · 라벨 · 손잡이와 누름쇠 · 압력계 · 고무 호스와 노즐. 앞 (라벨) 이 +x. seed 로 라벨의 돌아간 방향 · 자국이 다르다
class FireExtinguisher final : public Solid {
 public:
  explicit FireExtinguisher(unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "fire_extinguisher"; }

 private:
  static std::vector<SolidPart> make_parts(unsigned seed);
};

}  // namespace srf_simulator
