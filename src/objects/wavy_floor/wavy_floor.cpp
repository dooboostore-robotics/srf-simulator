#include "srf_simulator/objects/wavy_floor/wavy_floor.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

WavyFloor::WavyFloor(double width, double depth, std::string texture, double texture_size, double center_x, double center_y, unsigned seed)
    : Solid(make_parts(width, depth, texture, texture_size, center_x, center_y, seed), 0.0) {
  contact_shadow_ = ContactShadow::None;
}

double WavyFloor::ripple(double x, double y) { return 0.012 * std::sin(1.7 * x + 0.3) * std::cos(1.3 * y) + 0.005 * std::sin(4.1 * x + 2.3 * y); }

// seed 마다: 무늬 이음매 (없음 · 타일 한 장마다 · 반 장마다 · 두 배마다, 세로 줄만 또는 가로 · 세로) 와 가장자리 띠 (있음 · 없음).
//   물결 모양 · 진폭은 바꾸지 않는다: 러그 · 언덕 · 장애물이 같은 식 (ripple) 에 맞춰 있어서다.
std::vector<SolidPart> WavyFloor::make_parts(double width, double depth, const std::string& texture, double texture_size, double center_x, double center_y,
                                             unsigned seed) {
  constexpr double kCell = 0.05;  // 물결 격자 5 cm
  const int nx = std::max(1, static_cast<int>(std::lround(width / kCell))), ny = std::max(1, static_cast<int>(std::lround(depth / kCell)));
  const double dx = width / nx, dy = depth / ny;
  auto mesh = std::make_shared<Mesh>();
  // 격자점 (지역 x · y · 높이) — 법선은 물결 기울기로 구한다. uv 는 지역 m
  const auto point = [&](int i, int j) {
    const double x = -width / 2.0 + i * dx, y = -depth / 2.0 + j * dy;
    const double wx = center_x + x, wy = center_y + y;
    const double h = ripple(wx, wy), gx = (ripple(wx + 0.005, wy) - h) / 0.005, gy = (ripple(wx, wy + 0.005) - h) / 0.005;
    const double length = std::sqrt(gx * gx + gy * gy + 1.0);
    mesh->positions.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(h)});
    mesh->normals.push_back({static_cast<float>(-gx / length), static_cast<float>(-gy / length), static_cast<float>(1.0 / length)});
    mesh->uvs.push_back({static_cast<float>(x), static_cast<float>(y)});
    return static_cast<std::uint32_t>(mesh->positions.size() - 1);
  };
  for (int j = 0; j < ny; ++j) {
    for (int i = 0; i < nx; ++i) {
      const auto a = point(i, j), b = point(i + 1, j), c = point(i + 1, j + 1), d = point(i, j + 1);
      mesh->indices.insert(mesh->indices.end(), {a, b, c, a, c, d});
    }
  }
  Variation v(seed);
  const Surface surface{texture, texture_size, 0.25};  // 마루 · 타일 광택 (칠)
  std::vector<SolidPart> parts{mesh_part(mesh, 0, 0, 0, v.shade({1.0, 1.0, 1.0}, 0.02)).with(surface)};
  // 띠 (이음매 · 가장자리): 물결 위로 살짝 올린 어두운 띠 (화면에만)
  constexpr double kSeam = 0.008, kLift = 0.0008;
  const auto ribbon = [&](double px, double py, double dirx, double diry, double length, double half) {  // (px,py) 에서 (dirx,diry) 방향으로 length, 폭 2·half
    auto strip = std::make_shared<Mesh>();
    const int n = std::max(1, static_cast<int>(std::lround(length / kCell)));
    const double nxn = -diry, nyn = dirx;  // 띠 옆 방향 (수평)
    for (int k = 0; k <= n; ++k) {
      const double t = -length / 2.0 + length * k / n, sx = px + dirx * t, sy = py + diry * t;
      for (const double side : {-half, half}) {
        const double x = sx + nxn * side, y = sy + nyn * side, wx = center_x + x, wy = center_y + y;
        strip->positions.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(ripple(wx, wy) + kLift)});
        strip->normals.push_back({0.0F, 0.0F, 1.0F});
        strip->uvs.push_back({0.0F, 0.0F});
      }
    }
    for (int k = 0; k < n; ++k) {
      const auto a = static_cast<std::uint32_t>(2 * k), b = a + 1, c = a + 2, d = a + 3;
      strip->indices.insert(strip->indices.end(), {a, c, d, a, d, b});
    }
    SolidPart part = mesh_part(strip, 0, 0, 0, {0.62, 0.6, 0.56}).rough(roughness::kConcrete);
    part.sensed = false;
    return part;
  };
  // 이음매 간격 (seed): 0 없음 · 1 타일 한 장 · 2 반 장 · 3 두 장. 2 번 · 3 번 은 세로 줄만 (세로 줄 + 가로 줄 중 하나)
  const int seam = v.pick(4);
  const bool border = v.chance(0.5);
  const bool both = v.chance(0.6);
  if (seam != 0) {
    const double spacing = seam == 1 ? texture_size : seam == 2 ? texture_size / 2.0 : 2.0 * texture_size;
    const int lines_x = std::max(1, static_cast<int>(std::floor(width / spacing))), lines_y = std::max(1, static_cast<int>(std::floor(depth / spacing)));
    for (int k = 1; k <= lines_x; ++k) parts.push_back(ribbon(-width / 2.0 + k * width / (lines_x + 1), 0.0, 0.0, 1.0, depth, kSeam));
    if (both)
      for (int k = 1; k <= lines_y; ++k) parts.push_back(ribbon(0.0, -depth / 2.0 + k * depth / (lines_y + 1), 1.0, 0.0, width, kSeam));
  }
  if (border) {  // 가장자리 띠 (벽 쪽): 안쪽으로 4 cm
    parts.push_back(ribbon(-width / 2.0 + 0.02, 0.0, 0.0, 1.0, depth, 0.02));
    parts.push_back(ribbon(width / 2.0 - 0.02, 0.0, 0.0, 1.0, depth, 0.02));
    parts.push_back(ribbon(0.0, -depth / 2.0 + 0.02, 1.0, 0.0, width, 0.02));
    parts.push_back(ribbon(0.0, depth / 2.0 - 0.02, 1.0, 0.0, width, 0.02));
  }
  return parts;
}

}  // namespace srf_simulator
