#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 압축 베일: 골판지 · 페트 · 캔을 눌러 철끈 넷으로 묶은 덩어리. 배가 부르고 조각이 삐져나온다. seed 로 크기 · 배부름 · 삐져나온 조각이 다르다
class Bale final : public Solid {
 public:
  enum class Material { Cardboard, Pet, Can };
  explicit Bale(Material material = Material::Cardboard, double side = 1.1, double height = 1.1, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "bale"; }

 private:
  static std::vector<SolidPart> make_parts(Material material, double side, double height, unsigned seed);
};

}  // namespace srf_simulator
