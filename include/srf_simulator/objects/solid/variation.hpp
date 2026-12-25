#pragma once
// seed 로 오브젝트마다 조금씩 다르게: 같은 seed 면 늘 같은 모양 (시험 · 재현), 다르면 크기 · 색 · 기울기 · 소품이 달라진다.
#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_engine/util/random.hpp"

namespace srf_simulator {

class Variation : public srf_engine::Random {  // seed 난수 (srf-engine util/random) + 물건 겉모양 (색 · 재질 고르기)
 public:
  using srf_engine::Random::Random;

  // 색을 밝기 · 채도 조금 흔든다 (같은 재질도 물건마다 바래거나 짙다)
  std::array<double, 3> shade(std::array<double, 3> color, double amount) {
    const double k = uniform(1.0 - amount, 1.0 + amount);
    for (auto& c : color) c = std::clamp(c * k + uniform(-amount, amount) * 0.15, 0.0, 1.0);
    return color;
  }

  // 크기: 적었으면 (> 0) 그대로, 0 이면 흔한 크기 가운데 하나
  double size(double given, const std::vector<double>& usual) {
    const double picked = usual[static_cast<std::size_t>(pick(static_cast<int>(usual.size())))];
    if (given < 0.0) throw std::runtime_error("크기는 0 (seed 가 고른다) 이거나 0 보다 커야 한다");
    return given > 0.0 ? given : picked;
  }

  // 재질 변형 고르기: srf-simulator data/textures/<family>_<n>.jpg 중 choices 에 든 번호 하나 (그림 · 노멀 · 거칠기가 같이 바뀐다)
  std::string material(const std::string& family, const std::vector<int>& choices) { return family + "_" + std::to_string(choices[static_cast<std::size_t>(pick(static_cast<int>(choices.size())))]); }
};

}  // namespace srf_simulator
