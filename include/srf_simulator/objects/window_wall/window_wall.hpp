#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 바닥~천장 통창 벽: 유리 · 멀리언 (세로 프레임) · 주황 롤 블라인드. 길이가 x, 바깥이 +y
class WindowWall final : public Solid {
 public:
  explicit WindowWall(double length = 14.0, double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "window_wall"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double level);
};

}  // namespace srf_simulator
