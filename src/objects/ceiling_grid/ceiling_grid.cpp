#include "srf_simulator/objects/ceiling_grid/ceiling_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

CeilingGrid::CeilingGrid(double width, double depth, double level, unsigned seed) : Solid(worn(make_parts(width, depth, level, seed), seed, Wear::architecture()), 0) {
  contact_shadow_ = ContactShadow::None;
}

// seed 마다: 격자 간격 (0.6 · 0.9 · 1.2 m) · 바 단면 (T 바: 세운 날개 + 넓은 아랫판 · 얇은 바 · 아랫판만 얇은 바) · 가장자리 ㄱ 몰딩 있음 · 없음
std::vector<SolidPart> CeilingGrid::make_parts(double width, double depth, double level, unsigned seed) {
  struct Profile {
    double web_h, web_t, flange_w;  // 세운 날개 높이 · 두께 · 아랫판 폭 (0 이면 없음)
  };
  constexpr std::array<double, 3> kPitch{0.6, 0.9, 1.2};
  constexpr std::array<Profile, 3> kProfile{{{0.035, 0.006, 0.038}, {0.02, 0.005, 0.024}, {0.0, 0.006, 0.0}}};
  Variation v(seed);
  const double pitch = kPitch[static_cast<std::size_t>(v.pick(3))];
  const Profile profile = kProfile[static_cast<std::size_t>(v.pick(3))];
  const bool molding = v.chance(0.5);
  const Color steel{0.86, 0.86, 0.84};
  const Surface paint{"plastic_3", 0.3, 0.3};
  const double top = level - 0.004, bottom = level - profile.web_h;  // 아랫판은 천장 면 바로 밑
  const int nx = std::max(1, static_cast<int>(std::lround(width / pitch))), ny = std::max(1, static_cast<int>(std::lround(depth / pitch)));
  std::vector<SolidPart> parts;
  // 가로 · 세로 바 (천장 면에 붙는다): 바 한 줄 = 세운 날개 + 아랫판
  const auto bar = [&](double x, double y, bool along_x, double length) {
    const double hl = length / 2.0;
    const double hx = along_x ? hl : profile.web_t / 2.0, hy = along_x ? profile.web_t / 2.0 : hl;
    if (profile.web_h > 0.0) parts.push_back(box(x, y, hx, hy, bottom, profile.web_h - 0.004, steel, false, 0.0, true).with(paint));
    if (profile.flange_w > 0.0) {
      const double fx = along_x ? hl : profile.flange_w / 2.0, fy = along_x ? profile.flange_w / 2.0 : hl;
      parts.push_back(box(x, y, fx, fy, top, 0.004, steel, false, 0.0, true).with(paint));
    } else if (profile.web_h <= 0.0) {
      parts.push_back(box(x, y, hx, hy, top, 0.004, steel, false, 0.0, true).with(paint));
    }
  };
  for (int i = 1; i < nx; ++i) bar(-width / 2.0 + i * width / nx, 0.0, false, depth);
  for (int j = 1; j < ny; ++j) bar(0.0, -depth / 2.0 + j * depth / ny, true, width);
  if (molding) {  // 가장자리 ㄱ 몰딩: 벽 쪽 바닥 가장자리 따라 한 바퀴
    for (const double s : {-1.0, 1.0}) {
      parts.push_back(box(s * (width / 2.0 - 0.012), 0.0, 0.012, depth / 2.0, level - 0.02, 0.02, steel, false, 0.0, true).with(paint));
      parts.push_back(box(0.0, s * (depth / 2.0 - 0.012), width / 2.0, 0.012, level - 0.02, 0.02, steel, false, 0.0, true).with(paint));
    }
  }
  return parts;
}

}  // namespace srf_simulator
