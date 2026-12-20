#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 나무 책장: 옆판 · 위아래 판 · 선반 (3 ~ 5 칸, seed) · 뒤판 (있거나 없거나) · 받침 · 꽃병 + 선반마다 크기 · 색이 다른 책 (책은 눈과 광선에만). 앞이 +x
class Bookshelf final : public Solid {
 public:
  explicit Bookshelf(double width = 0.4, double depth = 0.8, double shelf_height = 1.8, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "bookshelf"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, double shelf_height, unsigned seed);
};

}  // namespace srf_simulator
