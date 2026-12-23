#include "srf_simulator/objects/barrel/barrel.hpp"

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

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
  // 몸통 옆 · 바닥 · (닫힌 것은) 윗면을 회전체 한 장으로
  std::vector<srf_simulator::Vec2f> profile{{0.0, 0.0}};
  for (int i = 0; i <= kRings; ++i) {
    const double t = static_cast<double>(i) / kRings;
    profile.push_back({radius(t), t * h});
  }
  if (lid == 0) {  // 열린 통: 안쪽 벽을 되돌아 바닥 (속이 보인다)
    for (int i = kRings; i >= 0; --i) {
      const double t = static_cast<double>(i) / kRings;
      profile.push_back({radius(t) - 0.012, 0.03 + t * (h - 0.03)});
    }
    profile.push_back({0.0, 0.03});
  } else {
    profile.push_back({0.0, h});
  }
  std::vector<SolidPart> parts{mesh_part(srf_simulator::lathe(profile, 32), 0, 0, 0, paint).with({"plastic", 0.5, 0.55})};
  // 테 (쇠띠): 두 줄 또는 세 줄 — 몸통 옆면 위 (가장자리가 도드라진다)
  const int hoops = 2 + v.pick(2);
  for (int i = 0; i < hoops; ++i) {
    const double t = (i + 1.0) / (hoops + 1.0);
    parts.push_back(cyl(0, 0, radius(t) * 1.01, t * h - 0.012, 0.024, rim, false).with({"plastic_1", 0.3, 0.5}));
  }
  if (lid != 0) {  // 닫힌 뚜껑 둘레 띠
    parts.push_back(cyl(0, 0, radius(1.0) * 1.015, h - 0.03, 0.03, rim, false).with({"plastic_1", 0.3, 0.5}));
  }
  if (lid == 2) {  // 마개 (뚜껑 가운데 작은 쇠 마개)
    parts.push_back(cyl(r * 0.55, 0.0, 0.03, h - 0.005, 0.015, {0.6, 0.6, 0.62}, false).with({"brushed_metal", 0.1, 0.7}).metal());
  }
  // 충돌: 옆면을 세 토막의 원기둥으로 근사 (아래 · 가운데 · 위의 반지름을 따른다) — 몸통이 보이는 모양과 맞는다
  for (int i = 0; i < 3; ++i) {
    const double t0 = i / 3.0, t1 = (i + 1) / 3.0, tm = (t0 + t1) / 2.0;
    parts.push_back(hidden(cyl(0, 0, radius(tm), t0 * h, (t1 - t0) * h, paint)));
  }
  return parts;
}

}  // namespace srf_simulator
