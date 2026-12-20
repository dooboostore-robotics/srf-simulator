#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 벽화 벽: 나무 부스러기 사진 느낌의 따뜻한 베이지 벽 (길이가 x)
class MuralWall final : public Solid {
 public:
  explicit MuralWall(double length = 8.0, double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "mural_wall"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double level);
};

}  // namespace srf_simulator
