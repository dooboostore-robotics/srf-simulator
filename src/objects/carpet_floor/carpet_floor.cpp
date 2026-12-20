#include "srf_simulator/objects/carpet_floor/carpet_floor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTile = 0.6;  // 카펫 사진 한 장이 덮는 크기 (m)
constexpr double kCell = 0.04;  // 카펫 결 칸 (m)
}  // namespace

CarpetFloor::CarpetFloor(double width, double depth, unsigned seed) : Solid(make_parts(width, depth, seed), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> CarpetFloor::make_parts(double width, double depth, unsigned seed) {
  struct Wave {
    double kx, ky, phase, amp;
  };
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::vector<Wave> waves;
  for (int k = 0; k < 3; ++k) {
    const double dir = 2 * kPi * u(rng), len = 0.4 + 0.6 * u(rng);
    waves.push_back({2 * kPi / len * std::cos(dir), 2 * kPi / len * std::sin(dir), 2 * kPi * u(rng), 0.001});
  }
  const double x0 = -width / 2, y0 = -depth / 2;
  const int nx = static_cast<int>(std::ceil(width / kCell)), ny = static_cast<int>(std::ceil(depth / kCell));
  std::vector<double> pile(static_cast<std::size_t>((nx + 1) * (ny + 1)));
  for (auto& v : pile) v = (2 * u(rng) - 1) * 0.0015;
  const auto z_at = [&](int i, int j) {
    const double x = x0 + i * kCell, y = y0 + j * kCell;
    double z = pile[static_cast<std::size_t>(j * (nx + 1) + i)];
    for (const auto& wv : waves) z += wv.amp * std::sin(wv.kx * x + wv.ky * y + wv.phase);
    return z;
  };
  // 그림 좌표 = m (Surface 크기 kTile 로 나눈다). 윗쪽 (+y) 이 그림 위
  const auto vertex = [&](int i, int j) { return std::array<float, 3>{static_cast<float>(x0 + i * kCell), static_cast<float>(y0 + j * kCell), static_cast<float>(z_at(i, j))}; };
  const auto uv = [&](int i, int j) { return std::array<float, 2>{static_cast<float>(i * kCell), static_cast<float>(depth - j * kCell)}; };
  auto mesh = std::make_shared<Mesh>();
  const auto push = [&](const std::array<float, 3>& a, const std::array<float, 3>& b, const std::array<float, 3>& c, const std::array<float, 2>& ta,
                        const std::array<float, 2>& tb, const std::array<float, 2>& tc) {
    const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    double nx2 = uy * vz - uz * vy, ny2 = uz * vx - ux * vz, nz2 = ux * vy - uy * vx;
    const double l = std::max(1e-12, std::sqrt(nx2 * nx2 + ny2 * ny2 + nz2 * nz2));
    const std::array<float, 3> n{static_cast<float>(nx2 / l), static_cast<float>(ny2 / l), static_cast<float>(nz2 / l)};
    const auto base = static_cast<std::uint32_t>(mesh->positions.size());
    mesh->positions.insert(mesh->positions.end(), {a, b, c});
    mesh->normals.insert(mesh->normals.end(), {n, n, n});
    mesh->uvs.insert(mesh->uvs.end(), {ta, tb, tc});
    mesh->indices.insert(mesh->indices.end(), {base, base + 1, base + 2});
  };
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i) {
      const auto a = vertex(i, j), b = vertex(i + 1, j), c = vertex(i + 1, j + 1), d = vertex(i, j + 1);
      push(a, b, c, uv(i, j), uv(i + 1, j), uv(i + 1, j + 1));
      push(a, c, d, uv(i, j), uv(i + 1, j + 1), uv(i, j + 1));
    }
  SolidPart floor = mesh_part(mesh, 0.0, 0.0, 0.0, {0.39, 0.42, 0.42});  // 색 곱 (실물 카펫은 사진보다 어둡다)
  floor.surface = Surface{"carpet_floor", kTile, 0.0, 1.0, 0.7};  // 대비 0.7: 실기 손목 D435 영상 (2026-12-14) 의 바닥 무늬 거칠기에 맞춘 값
  floor.sensed = false;  // 그리기만: 라이다 · 깊이 광선에 안 맞는다
  return {floor};
}

}  // namespace srf_simulator
