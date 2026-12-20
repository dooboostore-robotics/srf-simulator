#include "srf_simulator/objects/grass_hill/grass_hill.hpp"

#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

GrassHill::GrassHill(double radius, double height, unsigned seed) : Solid(make_parts(radius, height, seed), 0.0) {
  contact_shadow_ = ContactShadow::Footprint;
}

std::vector<SolidPart> GrassHill::make_parts(double radius, double height, unsigned seed) {
  Variation v(seed);
  // 언덕 옆모양: 가우스 (σ = 0.4 R) 를 가장자리에서 0 이 되게 누른 것. 아래 (r = R) 에서 위 (r = 0) 으로 올라가는 회전체
  constexpr double kSigma = 0.4, kSteps = 24.0;
  const double edge = std::exp(-1.0 / (2 * kSigma * kSigma));
  std::vector<Vec2f> profile;
  for (int i = 0; i <= static_cast<int>(kSteps); ++i) {
    const double r = radius * (1.0 - i / kSteps);
    const double g = (std::exp(-(r / radius) * (r / radius) / (2 * kSigma * kSigma)) - edge) / (1.0 - edge);
    profile.push_back({r, height * std::max(0.0, g)});
  }
  profile.back()[1] = height;  // 꼭대기는 정확히 높이
  SolidPart dome = mesh_part(lathe(profile, 40), 0, 0, 0, v.shade({0.35, 0.6, 0.3}, 0.06)).with({"grass.png", 0.5, 0.0});
  // 바퀴가 못 넘는 것: 원기둥 (밑 반지름 · 높이 한 덩이) 이 부딪힌다. 화면에는 돔이 보인다
  return {dome, hidden(cyl(0, 0, radius, 0.0, height, {0.35, 0.6, 0.3}))};
}

}  // namespace srf_simulator
