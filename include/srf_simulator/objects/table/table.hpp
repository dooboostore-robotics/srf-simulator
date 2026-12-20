#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 회의 탁자: 원목 상판 (seed: 테두리 캡슐 · 널빤지 여럿 · 각진 판) + 다리 (seed: 철제 받침 · 사각 기둥 넷 · 측판)
class Table final : public Solid {
 public:
  explicit Table(double width = 2.8, double depth = 1.2, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "table"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, unsigned seed);
};

}  // namespace srf_simulator
