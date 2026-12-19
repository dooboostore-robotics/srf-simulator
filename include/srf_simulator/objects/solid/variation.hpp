#pragma once
// seed 로 오브젝트마다 조금씩 다르게: 같은 seed 면 늘 같은 모양 (시험 · 재현), 다르면 크기 · 색 · 기울기 · 소품이 달라진다.
#include <algorithm>
#include <array>
#include <random>
#include <string>
#include <vector>

namespace srf_simulator {

class Variation {
 public:
  explicit Variation(unsigned seed) : rng_(seed * 2654435761U + 0x9e3779b9U) {}

  double uniform(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng_); }
  // base 를 ± fraction 비율만큼 흔든다
  double jitter(double base, double fraction) { return base * (1.0 + uniform(-fraction, fraction)); }
  bool chance(double p) { return uniform(0.0, 1.0) < p; }
  int pick(int count) { return std::uniform_int_distribution<int>(0, std::max(0, count - 1))(rng_); }
  // 색을 밝기 · 채도 조금 흔든다 (같은 재질도 물건마다 바래거나 짙다)
  std::array<double, 3> shade(std::array<double, 3> color, double amount) {
    const double k = uniform(1.0 - amount, 1.0 + amount);
    for (auto& c : color) c = std::clamp(c * k + uniform(-amount, amount) * 0.15, 0.0, 1.0);
    return color;
  }

  // 재질 변형 고르기: srf-simulator data/textures/<family>_<n>.jpg 중 choices 에 든 번호 하나 (그림 · 노멀 · 거칠기가 같이 바뀐다)
  std::string material(const std::string& family, const std::vector<int>& choices) { return family + "_" + std::to_string(choices[static_cast<std::size_t>(pick(static_cast<int>(choices.size())))]); }

 private:
  std::mt19937 rng_;
};

}  // namespace srf_simulator
