#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 바닥~천장 통창 벽: 유리 · 멀리언 (세로 프레임) · 블라인드 (롤 · 베네치안 · 커튼 · 없음). 길이가 x, 바깥이 +y
//   seed 로 멀리언 간격 · 가로 띠 (여닫이 칸) · 바깥 창턱 (0.16 m 나옴) · 블라인드 종류가 정해진다
class WindowWall final : public Solid {
 public:
  explicit WindowWall(double length = 14.0, double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "window_wall"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double level, unsigned seed);
};

}  // namespace srf_simulator
