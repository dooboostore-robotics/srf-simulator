#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 열린 노트북: 둥근 알루미늄 몸체 · 검은 자판 · 덮개 (seed 로 덮개 각도 · 놓인 방향 · 화면 켜짐). 몸체 · 덮개가 부딪힌다. 화면이 +x 쪽을 본다
class Laptop final : public Solid {
 public:
  explicit Laptop(double desk_height = 0.76, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "laptop"; }

 private:
  static std::vector<SolidPart> make_parts(double desk_height, unsigned seed);
};

}  // namespace srf_simulator
