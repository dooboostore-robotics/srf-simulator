#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 회의 탁자: 원목 상판 (모서리 둥근 캡슐 테두리) + 철제 다리 받침 둘
class Table final : public Solid {
 public:
  explicit Table(double width = 2.8, double depth = 1.2, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "table"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth);
};

}  // namespace srf_simulator
