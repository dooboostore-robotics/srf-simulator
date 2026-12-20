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
  return {mesh_part(mesh, 0, 0, 0, v.shade({1.0, 1.0, 1.0}, 0.02)).with(surface)};
}

}  // namespace srf_simulator
