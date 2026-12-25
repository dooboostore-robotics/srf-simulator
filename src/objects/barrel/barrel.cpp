#include "srf_simulator/objects/barrel/barrel.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kRings = 8;  // 옆면 단계 수 (세로)
}  // namespace

Barrel::Barrel(double barrel_radius, double barrel_height, unsigned seed) : Solid(worn(make_parts(barrel_radius, barrel_height, seed), seed, Wear::metal()), 20.0) {}

std::vector<SolidPart> Barrel::make_parts(double barrel_radius, double barrel_height, unsigned seed) {
  Variation v(seed);
  const double r = barrel_radius, h = barrel_height;
  // 몸통 모양: 곧은 통 · 배부른 통 (가운데가 부푼) · 위로 좁아지는 통
  const int shape = v.pick(3);
  const double taper = shape == 2 ? 0.12 : 0.0, bulge = shape == 1 ? 0.03 : 0.0;
  const auto radius = [&](double t) { return r * (1.0 - taper * t + bulge * std::sin(kPi * t)); };  // t = 0 아래 ~ 1 위
  // 뚜껑: 열린 통 (속이 보이는 컵) · 닫힌 통 · 닫힌 통 + 마개
  const int lid = v.pick(3);
  const Color paint = v.shade(std::array<Color, 3>{Color{0.12, 0.30, 0.62}, Color{0.62, 0.16, 0.12}, Color{0.2, 0.42, 0.22}}[static_cast<std::size_t>(v.pick(3))], 0.06);
  const Color rim = {paint[0] * 0.85, paint[1] * 0.85, paint[2] * 0.85};  // 테 · 띠는 몸통보다 조금 어둡다
  const int hoops = 2 + v.pick(2);  // 굴려 낸 테: 두 줄 또는 세 줄
  std::vector<double> levels{0.02 * h, 0.98 * h};
  for (int i = 1; i < kRings; ++i) levels.push_back(h * i / kRings);
  for (int i = 1; i <= hoops; ++i) {
    for (const double off : {-0.018, -0.011, -0.004, 0.004, 0.011, 0.018}) levels.push_back(h * i / (hoops + 1.0) + off);
  }
  std::sort(levels.begin(), levels.end());
  const auto wall = [&](double z) {
    double out = radius(z / h);
    for (int i = 1; i <= hoops; ++i) out += 0.012 * std::exp(-std::pow((z - h * i / (hoops + 1.0)) / 0.01, 2.0));
    return out;
  };
  // 몸통 옆 · 바닥 · (닫힌 것은) 윗면을 회전체 한 장으로. 아래 · 위 가장자리는 말려 있다
  const double r0 = radius(0.0), r1 = radius(1.0);
  std::vector<srf_simulator::Vec2f> profile{{0.0, 0.006}, {r0 - 0.012, 0.006}, {r0 - 0.008, 0.0}, {r0 + 0.004, 0.0}, {r0 + 0.006, 0.006}, {r0 + 0.004, 0.012}};
  for (const double z : levels) profile.push_back({wall(z), z});
  profile.insert(profile.end(), {{r1 + 0.004, h - 0.012}, {r1 + 0.006, h - 0.006}, {r1 + 0.003, h}, {r1 - 0.008, h}});
  if (lid == 0) {  // 열린 통: 안쪽 벽을 되돌아 바닥 (속이 보인다)
    for (auto z = levels.rbegin(); z != levels.rend(); ++z) {
      if (*z > 0.04) profile.push_back({wall(*z) - 0.012, *z});
    }
    profile.push_back({r0 - 0.014, 0.03});
    profile.push_back({0.0, 0.03});
  } else {  // 닫힌 통: 살짝 꺼진 뚜껑, 둥근 턱
    for (const auto& p : {std::array<double, 2>{0.99, 0.008}, {0.86, 0.008}, {0.83, 0.004}, {0.78, 0.004}, {0.75, 0.008}, {0.0, 0.008}}) profile.push_back({(r1 - 0.01) * p[0], h - p[1]});
  }
  std::vector<SolidPart> parts{mesh_part(srf_simulator::lathe(profile, 40), 0, 0, 0, paint).with({"plastic", 0.5, 0.55})};
  if (lid != 0) {  // 조임 띠와 그 볼트
    fittings::Pile band;
    band.add(srf_simulator::lathe({{r1 + 0.003, h - 0.026}, {r1 + 0.011, h - 0.024}, {r1 + 0.012, h - 0.014}, {r1 + 0.011, h - 0.004}, {r1 + 0.003, h - 0.002}}, 40));
    fittings::Pile clamp;
    for (const double side : {-1.0, 1.0}) clamp.add(srf_simulator::rounded_box(0.008, 0.004, 0.009, 0.002, 1), r1 + 0.012, side * 0.018, h - 0.014);
    clamp.add(fittings::tube({{r1 + 0.014, -0.032, h - 0.014}, {r1 + 0.014, 0.032, h - 0.014}}, 0.004, 8));
    parts.push_back(band.part(rim, {"plastic_1", 0.3, 0.5}));
    parts.push_back(clamp.part({0.6, 0.6, 0.62}, {"brushed_metal", 0.1, 0.7}).metal());
  }
  if (lid == 2) {  // 마개 둘: 큰 것 · 작은 것
    fittings::Pile bungs;
    for (const double side : {-1.0, 1.0}) {
      const double k = side < 0 ? 0.032 : 0.02;
      bungs.add(srf_simulator::lathe({{k, 0.0}, {k, 0.006}, {0.8 * k, 0.009}, {0.55 * k, 0.009}, {0.5 * k, 0.004}, {0.0, 0.004}}, 20), side * r * 0.6, 0.0, h - 0.008);
    }
    parts.push_back(bungs.part({0.6, 0.6, 0.62}, {"brushed_metal", 0.1, 0.7}).metal());
  }
  // 충돌: 옆면을 세 토막의 원기둥으로 근사 (아래 · 가운데 · 위의 반지름을 따른다) — 몸통이 보이는 모양과 맞는다
  for (int i = 0; i < 3; ++i) {
    const double t0 = i / 3.0, t1 = (i + 1) / 3.0, tm = (t0 + t1) / 2.0;
    parts.push_back(hidden(cyl(0, 0, radius(tm), t0 * h, (t1 - t0) * h, paint)));
  }
  return parts;
}

}  // namespace srf_simulator
