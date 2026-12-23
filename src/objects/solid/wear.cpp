#include "srf_simulator/objects/solid/wear.hpp"

#include <algorithm>
#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

namespace {

constexpr double kLift = 0.0004;  // 덧붙인 조각이 면에서 뜨는 거리 (면에 가려지지 않게)
constexpr int kMaxPerFace = 8;    // 큰 벽 · 천장도 면마다 이만큼까지

Color scaled(const Color& c, double k) { return {std::clamp(c[0] * k, 0.0, 1.0), std::clamp(c[1] * k, 0.0, 1.0), std::clamp(c[2] * k, 0.0, 1.0)}; }

// 넓이 × 밀도 만큼 (소수 부분은 그 확률로 하나 더)
int count(Variation& v, double density, double area) {
  const double n = density * area;
  return std::min(kMaxPerFace, static_cast<int>(n) + (v.chance(n - std::floor(n)) ? 1 : 0));
}

}  // namespace

std::vector<SolidPart> worn(std::vector<SolidPart> parts, unsigned seed, const Wear& wear) {
  Variation v(seed * 2246822519U + 374761393U);
  const std::size_t original = parts.size();
  // 찌그러짐은 물건 하나에 한 장의 흔들림 (자리의 함수) — 맞닿은 메시 부품 (캔 몸통 · 테 · 뚜껑) 이 같이 움직여 틈이 벌어지지 않는다
  const double dent = wear.dents * v.uniform(0.4, 1.4);
  const unsigned dent_seed = v.next_seed();
  std::vector<SolidPart> added;
  for (std::size_t i = 0; i < original; ++i) {
    SolidPart& part = parts[i];
    if (!part.visible || part.pitch != 0.0) continue;
    if (part.shape == SolidShape::Mesh) {  // 찌그러짐: 메시를 seed 로 흔든다 (부품마다 다르게)
      // 네 꼭짓점 판 (그림 판 · 표지) 은 상자 겉에 붙어 있어 그대로 둔다 (흔들면 상자 속으로 들어간다)
      if (dent > 0.0 && part.mesh && part.mesh->positions.size() > 4) part.mesh = crumple(*part.mesh, dent, dent_seed, wear.dent_frequency);
      continue;
    }
    if (part.shape != SolidShape::Box || part.height < 0.02 || std::min(part.a, part.b) < 0.005) continue;
    const double c = std::cos(part.yaw), s = std::sin(part.yaw);
    // 부품 지역 (lx, ly) → 물건 좌표
    const auto at = [&](double lx, double ly) { return std::pair<double, double>{part.x + c * lx - s * ly, part.y + s * lx + c * ly}; };
    const auto patch = [&](double lx, double ly, double z0, double hx, double hy, double h, Color color, double yaw, const Surface& surface) {
      const auto [x, y] = at(lx, ly);
      SolidPart p = box(x, y, hx, hy, z0, h, color, false, part.yaw + yaw, part.overhead);
      p.surface = surface;
      p.sensed = false;  // 겉모양만 — 물리 · 센서 광선에는 없다
      added.push_back(p);
    };
    const Surface faded{part.surface.texture, part.surface.size, part.surface.gloss * 0.6, 1.0, 1.0, part.surface.roughness, part.surface.metallic};
    // 옆면 넷 (±x · ±y): 아래쪽 (발 · 손 닿는 높이) 에 더 많다
    for (int f = 0; f < 4; ++f) {
      const bool on_x = f < 2;
      const double sign = (f % 2 == 0) ? 1.0 : -1.0;
      const double half_along = on_x ? part.b : part.a, half_out = on_x ? part.a : part.b;
      const double area = 2.0 * half_along * part.height;
      const auto place = [&](double size, double thin, Color color, const Surface& surface, double lift) {
        const double along = v.uniform(-half_along + size / 2.0, half_along - size / 2.0);
        const double h = std::min(part.height * 0.9, size * v.uniform(0.5, 1.2));
        const double z0 = part.z0 + std::pow(v.uniform(0.0, 1.0), 1.6) * std::max(0.0, part.height - h);
        const double out = sign * (half_out + lift);
        if (on_x) patch(out, along, z0, thin, std::max(0.002, size / 2.0), h, color, 0.0, surface);
        else patch(along, out, z0, std::max(0.002, size / 2.0), thin, h, color, 0.0, surface);
      };
      if (half_along * 2.0 < 0.03) continue;
      for (int k = 0, n = count(v, wear.scuffs, area); k < n; ++k)
        place(std::min(half_along * 1.6, wear.size * v.uniform(0.5, 1.6)), 0.0002, scaled(part.color, v.uniform(1.0 - wear.fade, 1.0 + wear.fade)), faded, kLift);
      for (int k = 0, n = count(v, wear.stains, area); k < n; ++k) {
        const Color dark = scaled(part.color, 1.0 - wear.grime * v.uniform(0.6, 1.3));
        for (int blob = 0, m = 1 + v.pick(3); blob < m; ++blob)  // 얼룩: 작은 조각 몇 개가 겹친 모양
          place(std::min(half_along * 1.2, wear.size * v.uniform(0.2, 0.6)), 0.0002, dark, faded, kLift * 1.5);  // 같은 그림을 어둡게 (바탕 무늬가 비친 때)
      }
    }
    // 윗면: 바랜 자리 · 얼룩 (원 모양이 아닌 비뚤어진 판)
    const double top_area = 4.0 * part.a * part.b, top = part.z0 + part.height;
    for (int k = 0, n = count(v, wear.scuffs * 0.6, top_area); k < n; ++k) {
      const double size = std::min(2.0 * std::min(part.a, part.b), wear.size * v.uniform(0.6, 2.0));
      patch(v.uniform(-part.a + size / 2, part.a - size / 2), v.uniform(-part.b + size / 2, part.b - size / 2), top + kLift, size / 2.0, size * v.uniform(0.2, 0.5), 0.0002,
            scaled(part.color, v.uniform(1.0 - wear.fade, 1.0 + wear.fade)), v.uniform(-1.5, 1.5), faded);
    }
    for (int k = 0, n = count(v, wear.stains * 0.6, top_area); k < n; ++k) {
      const double size = std::min(2.0 * std::min(part.a, part.b), wear.size * v.uniform(0.3, 0.9));
      patch(v.uniform(-part.a + size / 2, part.a - size / 2), v.uniform(-part.b + size / 2, part.b - size / 2), top + kLift * 1.5, size / 2.0, size / 2.0 * v.uniform(0.5, 1.0), 0.0002,
            scaled(part.color, 1.0 - wear.grime * v.uniform(0.6, 1.3)), v.uniform(-1.5, 1.5), faded);
    }
    // 윗모서리 이 빠짐 · 찢김: 모서리에 박힌 짙은 작은 조각 (안쪽 바탕이 드러난 자리)
    const double rim = 4.0 * (part.a + part.b);
    for (int k = 0, n = count(v, wear.chips, rim); k < n; ++k) {
      const double size = std::min(0.4 * std::min(part.a, part.b) + 0.002, v.uniform(0.003, 0.012));
      const int edge = v.pick(4);
      const bool on_x = edge < 2;
      const double sign = edge % 2 == 0 ? 1.0 : -1.0;
      const double along = v.uniform(-1.0, 1.0) * ((on_x ? part.b : part.a) - size);
      const double out = sign * ((on_x ? part.a : part.b) - size * 0.35);
      const double depth = std::min(part.height * 0.5, size * v.uniform(0.6, 1.4));
      patch(on_x ? out : along, on_x ? along : out, top - depth + kLift, size * 0.5, size * 0.5, depth, scaled(part.color, v.uniform(0.45, 0.65)), 0.0, faded);  // 같은 바탕이 짙게 드러난 자리
    }
  }
  parts.insert(parts.end(), added.begin(), added.end());
  return parts;
}

}  // namespace srf_simulator
