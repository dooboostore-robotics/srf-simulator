#include "srf_simulator/objects/carpet_floor/carpet_floor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTile = 0.6;   // 카펫 사진 한 장이 덮는 크기 (m)
constexpr double kCell = 0.04;  // 카펫 결 칸 (m)
}  // namespace

CarpetFloor::CarpetFloor(double width, double depth, unsigned seed, int pattern) : Solid(make_parts(width, depth, seed, pattern), 0) {
  contact_shadow_ = ContactShadow::None;
}

// 바닥 (굴곡 · 결) 은 seed 로 정해지는 물결 · 결이고, 무늬는 따로 고른다 (같은 물결 위에 얹는 띠 메시):
//   무늬 0 = 무늬 없음 · 1 = 세로 띠 (빨강 또는 남색 두 가지) · 2 = 격자 (가로 · 세로 띠 겹침) · 3 = 카펫 타일 이음매 (0.5 m 간격 어두운 줄)
std::vector<SolidPart> CarpetFloor::make_parts(double width, double depth, unsigned seed, int pattern_choice) {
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
  const auto vertex = [&](int i, int j, double lift) {
    return std::array<float, 3>{static_cast<float>(x0 + i * kCell), static_cast<float>(y0 + j * kCell), static_cast<float>(z_at(i, j) + lift)};
  };
  const auto uv = [&](int i, int j) { return std::array<float, 2>{static_cast<float>(i * kCell), static_cast<float>(depth - j * kCell)}; };
  // 칸 (i, j) 하나를 메시에 넣는다 (keep 이 거짓이면 건너뜀). lift = 칸 높이 얹기 (띠는 결 위로 조금 올린다)
  const auto emit = [&](Mesh& mesh, double lift, const auto& keep) {
    const auto push = [&](const std::array<float, 3>& a, const std::array<float, 3>& b, const std::array<float, 3>& c, const std::array<float, 2>& ta,
                          const std::array<float, 2>& tb, const std::array<float, 2>& tc) {
      const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
      const double nx2 = uy * vz - uz * vy, ny2 = uz * vx - ux * vz, nz2 = ux * vy - uy * vx;
      const double l = std::max(1e-12, std::sqrt(nx2 * nx2 + ny2 * ny2 + nz2 * nz2));
      const std::array<float, 3> n{static_cast<float>(nx2 / l), static_cast<float>(ny2 / l), static_cast<float>(nz2 / l)};
      const auto base = static_cast<std::uint32_t>(mesh.positions.size());
      mesh.positions.insert(mesh.positions.end(), {a, b, c});
      mesh.normals.insert(mesh.normals.end(), {n, n, n});
      mesh.uvs.insert(mesh.uvs.end(), {ta, tb, tc});
      mesh.indices.insert(mesh.indices.end(), {base, base + 1, base + 2});
    };
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        if (!keep(i, j)) continue;
        const auto a = vertex(i, j, lift), b = vertex(i + 1, j, lift), c = vertex(i + 1, j + 1, lift), d = vertex(i, j + 1, lift);
        push(a, b, c, uv(i, j), uv(i + 1, j), uv(i + 1, j + 1));
        push(a, c, d, uv(i, j), uv(i + 1, j + 1), uv(i, j + 1));
      }
  };
  Variation v(seed * 2654435761U + 1U);  // 띠 색
  // 무늬 넷 × 폭 (간격) 둘을 seed 로 돌려 이어진 seed 여덟이 고르게 달라지게 한다
  const int pattern = pattern_choice >= 0 ? pattern_choice : static_cast<int>(seed % 4);
  const bool narrow = seed / 4 % 2 == 0;
  const Surface carpet{"carpet_floor", kTile, 0.0, 1.0, 0.7};  // 대비 0.7: 실기 손목 D435 영상 (2026-12-14) 의 바닥 무늬 거칠기에 맞춘 값
  auto mesh = std::make_shared<Mesh>();
  emit(*mesh, 0.0, [](int, int) { return true; });
  SolidPart floor = mesh_part(mesh, 0.0, 0.0, 0.0, {0.39, 0.42, 0.42});  // 색 곱 (실물 카펫은 사진보다 어둡다)
  floor.surface = carpet;
  floor.sensed = false;  // 그리기만: 라이다 · 깊이 광선에 안 맞는다
  std::vector<SolidPart> parts{floor};
  const double band = narrow ? 0.2 : 0.4;  // 띠 폭 (m)
  // 띠 한 줄 = 얇은 상자 (화면에만): 세로 띠 (across_x) 는 x 방향 폭 band, 가로 띠는 y 방향. 홀수 칸만 칠한다
  const auto stripe = [&](bool across_x, const Color& tint, double lift, double band, std::vector<SolidPart>& into) {
    const double s0 = across_x ? x0 : y0, s1 = across_x ? -x0 : -y0;
    for (int k = 0; s0 + k * band < s1; ++k) {
      if (k % 2 == 0) continue;
      const double a = s0 + k * band, b = std::min(s0 + (k + 1) * band, s1), c = (a + b) / 2.0, half = (b - a) / 2.0;
      SolidPart part = across_x ? box(c, 0.0, half, depth / 2.0, lift, 0.002, tint, false) : box(0.0, c, width / 2.0, half, lift, 0.002, tint, false);
      part.sensed = false;
      part.surface = carpet;
      into.push_back(part);
    }
  };
  if (pattern == 1) {  // 세로 띠: 빨강 또는 남색
    const Color tint = v.chance(0.5) ? Color{0.6, 0.22, 0.2} : Color{0.24, 0.3, 0.55};
    stripe(true, tint, 0.0012, band, parts);
  } else if (pattern == 2) {  // 격자: 세로 띠 위에 가로 띠 (겹친 자리는 조금 더 짙게 보이게 높이를 달리한다)
    stripe(true, {0.6, 0.22, 0.2}, 0.0012, band, parts);
    stripe(false, {0.24, 0.3, 0.55}, 0.0016, band == 0.2 ? 0.3 : 0.6, parts);  // 가로 띠는 세로 띠와 다른 폭
  } else if (pattern == 3) {  // 카펫 타일 이음매: 0.5 m (또는 1 m) 마다 어두운 줄 (가로 · 세로) — 줄 하나가 얇은 상자 (화면에만)
    const double seam_pitch = narrow ? 0.5 : 1.0;
    const Color seam_color{0.25, 0.26, 0.26};
    for (double x = x0 + seam_pitch / 2.0; x < -x0; x += seam_pitch) {
      SolidPart part = box(x, 0.0, 0.006, depth / 2.0, 0.0, 0.004, seam_color, false);
      part.sensed = false;
      part.surface = carpet;
      parts.push_back(part);
    }
    for (double y = y0 + seam_pitch / 2.0; y < -y0; y += seam_pitch) {
      SolidPart part = box(0.0, y, width / 2.0, 0.006, 0.0, 0.004, seam_color, false);
      part.sensed = false;
      part.surface = carpet;
      parts.push_back(part);
    }
  }
  return parts;
}

}  // namespace srf_simulator
