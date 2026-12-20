#include "srf_simulator/objects/rug/rug.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/wavy_floor/wavy_floor.hpp"

namespace srf_simulator {

Rug::Rug(double length, double width, double center_x, double center_y, unsigned seed) : Solid(make_parts(length, width, center_x, center_y, seed), 0.0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> Rug::make_parts(double length, double width, double center_x, double center_y, unsigned seed) {
  constexpr int kCells = 16;  // 가로 · 세로 격자 (물결을 따라간다)
  Variation v(seed);
  auto mesh = std::make_shared<Mesh>();
  // 그림 한 장 = 러그 전체 (uv 0..1). 높이는 물결 + 4 mm
  const auto point = [&](int i, int j) {
    const double u = static_cast<double>(i) / kCells, w = static_cast<double>(j) / kCells;
    const double x = (u - 0.5) * length, y = (w - 0.5) * width;
    const double h = WavyFloor::ripple(center_x + x, center_y + y) + 0.004;
    mesh->positions.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(h)});
    mesh->normals.push_back({0.0F, 0.0F, 1.0F});
    mesh->uvs.push_back({static_cast<float>(u), static_cast<float>(1.0 - w)});
    return static_cast<std::uint32_t>(mesh->positions.size() - 1);
  };
  for (int j = 0; j < kCells; ++j) {
    for (int i = 0; i < kCells; ++i) {
      const auto a = point(i, j), b = point(i + 1, j), c = point(i + 1, j + 1), d = point(i, j + 1);
      mesh->indices.insert(mesh->indices.end(), {a, b, c, a, c, d});
    }
  }
  return {mesh_part(mesh, 0, 0, 0, v.shade({1.0, 1.0, 1.0}, 0.03)).with({"rug.png", 1.0, 0.0})};
}

}  // namespace srf_simulator
