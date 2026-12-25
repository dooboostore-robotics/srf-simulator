#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 표지판 (글씨는 +x 를 본다): 알루미늄 판 + 글씨 그림 + 나사 넷. hang > 0 이면 위에서 두 줄 쇠막대로 매단다 (양면). 그림은 data/textures/sign_<image>.png (가로 : 세로 = 4 : 1). 원점 = 판 가운데의 아랫변
class Sign final : public Solid {
 public:
  explicit Sign(const std::string& image = "exit", double width = 1.2, double hang = 0.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "sign"; }

 private:
  static std::vector<SolidPart> make_parts(const std::string& image, double width, double hang, unsigned seed);
};

}  // namespace srf_simulator
