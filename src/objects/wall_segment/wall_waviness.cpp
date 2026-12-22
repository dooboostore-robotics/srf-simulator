#include "srf_simulator/objects/wall_segment/wall_waviness.hpp"

#include <algorithm>
#include <cmath>

#include "srf_engine/util/random.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kLongShare = 0.8;  // 크기 중 긴 파장의 몫
}  // namespace

WallWaviness::WallWaviness(double length, double thickness, double amplitude, unsigned seed) : half_length_(length / 2.0), half_thickness_(thickness / 2.0) {
  srf_engine::Random random(seed);
  for (auto& face : waves_) {
    std::array<double, 6> length_of{};
    for (std::size_t i = 0; i < face.size(); ++i) length_of[i] = i < 3 ? random.uniform(1.0 + i, 2.0 + i) : random.uniform(0.4, 1.0);  // 긴 휨 셋은 1 ~ 2 · 2 ~ 3 · 3 ~ 4 m
    const double long_sum = length_of[0] + length_of[1] + length_of[2], short_sum = length_of[3] + length_of[4] + length_of[5];
    for (std::size_t i = 0; i < face.size(); ++i) {
      // 파장에 비례한 크기 (긴 휨일수록 크다). 크기의 합 = amplitude 라 어디서도 그것을 넘지 않는다
      const double share = i < 3 ? kLongShare * length_of[i] / long_sum : (1.0 - kLongShare) * length_of[i] / short_sum;
      const double direction = random.uniform(0.0, kPi), k = 2.0 * kPi / length_of[i];
      face[i] = {k * std::cos(direction), k * std::sin(direction), random.uniform(0.0, 2.0 * kPi), amplitude * share};
    }
  }
}

double WallWaviness::outward(bool front, double x, double z) const {
  const double edge = std::clamp((half_length_ - std::abs(x)) / kEdge, 0.0, 1.0);
  double sum = 0.0;
  for (const auto& w : waves_[front ? 1 : 0]) sum += w.amplitude * std::sin(w.kx * x + w.kz * z + w.phase);
  return sum * edge * edge * (3.0 - 2.0 * edge);
}

std::shared_ptr<const Mesh> WallWaviness::bend(const Mesh& mesh, double x, double y, double z, double yaw) const {
  const double c = std::cos(yaw), s = std::sin(yaw);
  return warped(mesh, [&](Vec3f p) {
    const Vec3f q{x + c * p[0] - s * p[1], y + s * p[0] + c * p[1], z + p[2]};
    const double side = std::clamp(q[1] / half_thickness_, -1.0, 1.0);  // 벽 속 (윗면 · 끝 면) 은 두 면 사이를 잇는다
    return Vec3f{q[0], q[1] + side * outward(side > 0.0, q[0], q[2]), q[2]};
  });
}

}  // namespace srf_simulator
