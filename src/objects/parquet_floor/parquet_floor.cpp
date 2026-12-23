#include "srf_simulator/objects/parquet_floor/parquet_floor.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/mesh/mesh_build.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

namespace {
constexpr double kTile = 1.6;    // 마루 그림 한 장이 덮는 크기 (m)
constexpr double kTop = 0.003;   // 윗면 z = 3 mm (기본 바닥 · 격자보다 살짝 위)
constexpr double kGroove = 0.0015;  // 판자 이음매 폭 (m)

struct Rect {
  double x0, x1, y0, y1;
};

// 판자 한 장: 윗면 (그림 위치를 판자마다 조금씩 어긋나게) + 이음매 네 줄 (어두운 띠)
void add_plank(Mesh& planks, Mesh& grooves, const Rect& r, Variation& v) {
  const float z = static_cast<float>(kTop);
  const float ou = static_cast<float>(v.uniform(0.0, 1.0)), ov = static_cast<float>(v.uniform(0.0, 1.0));
  const float u0 = static_cast<float>(r.x0 / kTile) + ou, u1 = static_cast<float>(r.x1 / kTile) + ou;
  const float w0 = static_cast<float>(r.y0 / kTile) + ov, w1 = static_cast<float>(r.y1 / kTile) + ov;
  add_quad(planks, {static_cast<float>(r.x0), static_cast<float>(r.y0), z}, {static_cast<float>(r.x1), static_cast<float>(r.y0), z},
           {static_cast<float>(r.x1), static_cast<float>(r.y1), z}, {static_cast<float>(r.x0), static_cast<float>(r.y1), z}, {0, 0, 1}, u0, w0, u1, w1);
  const float g = static_cast<float>(kGroove), zg = z + 0.0001F;
  const float x0 = static_cast<float>(r.x0), x1 = static_cast<float>(r.x1), y0 = static_cast<float>(r.y0), y1 = static_cast<float>(r.y1);
  add_quad(grooves, {x0, y0 - g, zg}, {x1, y0 - g, zg}, {x1, y0 + g, zg}, {x0, y0 + g, zg}, {0, 0, 1});
  add_quad(grooves, {x0, y1 - g, zg}, {x1, y1 - g, zg}, {x1, y1 + g, zg}, {x0, y1 + g, zg}, {0, 0, 1});
  add_quad(grooves, {x0 - g, y0, zg}, {x0 + g, y0, zg}, {x0 + g, y1, zg}, {x0 - g, y1, zg}, {0, 0, 1});
  add_quad(grooves, {x1 - g, y0, zg}, {x1 + g, y0, zg}, {x1 + g, y1, zg}, {x1 - g, y1, zg}, {0, 0, 1});
}

}  // namespace

ParquetFloor::ParquetFloor(double width, double depth, unsigned seed) : Solid(worn(make_parts(width, depth, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

// seed 마다 판자 폭 (0.09 · 0.12 · 0.18 m) · 길이 (0.45 · 0.9 m) · 짜임: 바른 줄 (½ 엇갈림) · 바른 줄 (⅓ 엇갈림) · 바구니짜기 (2 줄 묶음 방향 교차) · 맞댄 격자
std::vector<SolidPart> ParquetFloor::make_parts(double width, double depth, unsigned seed) {
  Variation v(seed);
  const double plank_w = std::array<double, 3>{0.09, 0.12, 0.18}[static_cast<std::size_t>(v.pick(3))];
  const double plank_l = std::array<double, 2>{0.45, 0.9}[static_cast<std::size_t>(v.pick(2))];
  const int pattern = v.pick(4);
  const double x0 = -width / 2.0, y0 = -depth / 2.0;
  auto planks = std::make_shared<Mesh>();
  auto grooves = std::make_shared<Mesh>();
  if (pattern == 2) {  // 바구니짜기: 판자 길이 정사각 칸마다 가로 · 세로 방향이 번갈아 (줄 두 개씩 묶음)
    const int nx = std::max(1, static_cast<int>(std::ceil(width / plank_l))), ny = std::max(1, static_cast<int>(std::ceil(depth / plank_l)));
    const int strips = std::max(1, static_cast<int>(std::lround(plank_l / plank_w)));
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const double cx0 = x0 + i * plank_l, cy0 = y0 + j * plank_l;
        for (int k = 0; k < strips; ++k) {
          const double s0 = plank_l * k / strips, s1 = plank_l * (k + 1) / strips;
          const bool along_x = (i + j) % 2 == 0;
          const Rect r = along_x ? Rect{cx0, cx0 + plank_l, cy0 + s0, cy0 + s1} : Rect{cx0 + s0, cx0 + s1, cy0, cy0 + plank_l};
          const Rect c{std::max(r.x0, -width / 2.0), std::min(r.x1, width / 2.0), std::max(r.y0, -depth / 2.0), std::min(r.y1, depth / 2.0)};
          if (c.x1 > c.x0 + 1e-6 && c.y1 > c.y0 + 1e-6) add_plank(*planks, *grooves, c, v);
        }
      }
  } else {  // 줄마다 판자 길이 방향 = x. 줄 엇갈림: ½ (0) · ⅓ (1) · 없음 (3)
    const int rows = std::max(1, static_cast<int>(std::lround(depth / plank_w)));
    const double dy = depth / rows;
    for (int r = 0; r < rows; ++r) {
      const double shift = pattern == 0 ? (r % 2) * 0.5 * plank_l : pattern == 1 ? (r % 3) * plank_l / 3.0 : 0.0;
      for (double x = x0 - shift; x < -x0; x += plank_l) {
        const Rect c{std::max(x, x0), std::min(x + plank_l, -x0), y0 + r * dy, y0 + (r + 1) * dy};
        if (c.x1 > c.x0 + 1e-6) add_plank(*planks, *grooves, c, v);
      }
    }
  }
  const Color tone = v.shade({0.97, 0.94, 0.9}, 0.05);
  SolidPart floor = mesh_part(planks, 0, 0, 0, tone).with({v.material("floor", {1, 2, 4}), 1.0, 0.25});  // 그림 한 장 = 1 타일 (uv 는 kTile 단위)
  std::vector<SolidPart> parts{floor, mesh_part(grooves, 0, 0, 0, {0.5, 0.38, 0.27}).rough(roughness::kWood)};
  if (v.chance(0.5)) {  // 문턱 띠: 벽 둘레에 판자 폭만큼 어두운 나무 띠 (상자, 화면에만)
    const Color trim{0.7, 0.55, 0.4};
    const double t = plank_w, hx = width / 2.0, hy = depth / 2.0;
    parts.push_back(box(0, hy - t / 2.0, hx, t / 2.0, 0.0, kTop + 0.0004, trim, false, 0.0, false).rough(roughness::kWood));
    parts.push_back(box(0, -hy + t / 2.0, hx, t / 2.0, 0.0, kTop + 0.0004, trim, false, 0.0, false).rough(roughness::kWood));
    parts.push_back(box(hx - t / 2.0, 0, t / 2.0, hy, 0.0, kTop + 0.0004, trim, false, 0.0, false).rough(roughness::kWood));
    parts.push_back(box(-hx + t / 2.0, 0, t / 2.0, hy, 0.0, kTop + 0.0004, trim, false, 0.0, false).rough(roughness::kWood));
  }
  return parts;
}

}  // namespace srf_simulator
