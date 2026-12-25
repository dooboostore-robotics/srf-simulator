#include "srf_simulator/objects/pokemon_soda_bottle/pokemon_soda_bottle.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

PokemonSodaBottle::PokemonSodaBottle(bool bare, bool crushed, double fill, unsigned seed, bool brand)
    : Solid(worn(brand ? make_parts(bare, crushed, fill, seed) : unbranded(make_parts(bare, crushed, fill, seed), seed), seed, Wear::item()), 0.018 + 0.22 * std::clamp(fill, 0.0, 1.0) * 0.8), fill_(std::clamp(fill, 0.0, 1.0)) {  // 빈 병 18 g + 음료 (몸통 가득 ≈ 176 g)
  graspable = true;
}

std::vector<SolidPart> PokemonSodaBottle::make_parts(bool bare, bool crushed, double fill, unsigned seed) {
  Variation v(seed);
  // seed: 라벨이 보이는 면 (5각 기둥 다섯 면 중) · 찌그러지지 않은 병도 작게 눌린 자국 (30 %) · 뚜껑 색
  const double turn = 6.283185307179586 / 5.0 * v.pick(5);
  // 찌그러짐 (실제 PET 이 눌리는 모양): 손으로 쥐어 짜면 몸통 가운데가 한 쪽으로 납작해지고 (단면이 눌린 타원), 납작한 띠의 위아래 끝과
  //   가로로 꺾인 줄 (2 ~ 4 개) 에서 날카롭게 접힌다. 멀쩡한 병도 손가락에 눌린 자국 (0 ~ 2 개) — 출렁이지 않는다
  const double flat = v.uniform(0.45, 0.7), toward = v.uniform(0.0, 3.1416), band_lo = v.uniform(0.12, 0.3), band_hi = v.uniform(0.7, 0.88);
  std::vector<double> grooves;
  for (int i = 0, n = crushed ? 2 + v.pick(3) : 0; i < n; ++i) grooves.push_back(v.uniform(band_lo, band_hi));
  struct Press {
    double angle, t, half_angle, half_t, depth;
  };
  std::vector<Press> presses;
  for (int i = 0, n = crushed ? 0 : v.pick(3); i < n; ++i) presses.push_back({v.uniform(0.0, 6.2832), v.uniform(0.2, 0.8), v.uniform(0.2, 0.45), v.uniform(0.08, 0.2), v.uniform(0.03, 0.08)});
  const auto shape = [=](double angle, double t) {
    double s = 1.0;
    if (crushed) {
      const double ramp = 0.08;  // 납작한 띠로 들어가는 짧은 비탈 (양 끝이 접힌 선)
      const double in = std::clamp(std::min(t - band_lo, band_hi - t) / ramp, 0.0, 1.0);
      const double k = 1.0 - (1.0 - flat) * in, c = std::cos(angle - toward), sn = std::sin(angle - toward);
      s = 1.0 / std::sqrt(c * c / (k * k) + sn * sn);  // 한 쪽으로 눌린 타원
      for (const double g : grooves) s *= 1.0 - 0.12 * std::max(0.0, 1.0 - std::abs(t - g) / 0.025);
    }
    for (const auto& p : presses) {
      const double da = std::abs(std::remainder(angle - p.angle, 6.283185307179586));
      s -= p.depth * std::max(0.0, 1.0 - da / p.half_angle) * std::max(0.0, 1.0 - std::abs(t - p.t) / p.half_t);
    }
    return s;
  };
  const double r = kDiameter / 2.0;          // 5각형 외접 반지름
  const double neck_r = 0.0105, cap_r = 0.0115;
  const double shoulder_top = 0.150;         // 어깨가 목에 닿는 높이
  const double cap_h = 0.017, ring_h = 0.003;
  const Surface clear{"plastic_1", 0.05, 1.3, 0.26, 1.0, roughness::kGlass};  // 투명 PET (뒤가 비친다)
  const Color plastic{0.70, 0.80, 0.86};
  std::vector<SolidPart> parts;
  // 바닥 (실제 PET 두 가지): 5각 꽃잎 발 (가운데가 4 mm 들어가고 발 다섯이 밖으로) 또는 둥근 바닥 (발 없이 고리로 닫힌 것)
  const bool petaloid = v.chance(0.6);
  if (petaloid) parts.push_back(mesh_part(lathe({{0.0, 0.004}, {0.55 * r, 0.0025}, {0.80 * r, 0.0}, {0.90 * r, 0.0}, {r, kBase}}, 5), 0, 0, 0, plastic, turn).with(clear));
  else parts.push_back(mesh_part(lathe({{0.0, 0.002}, {0.70 * r, 0.0}, {0.92 * r, 0.0}, {r, kBase}}, 40), 0, 0, 0, plastic, turn).with(clear));
  // 몸통: 5각 기둥에 사진 한 바퀴 (알파: 라벨 불투명 · 나머지 투명)
  const double body = kBodyTop - kBase;
  parts.push_back(mesh_part(wrapped_prism(r, r, body, 5, shape), 0, 0, kBase, {1, 1, 1}, turn)
                      .with({bare ? "pokemon_soda_220ml_bare_wrap.png" : "pokemon_soda_220ml_wrap.png", 1.0, 1.0}).rough(roughness::kPlastic));
  // 어깨: 5각이 둥글게 좁아져 목으로 (윗면이 비지 않게 목 반지름까지)
  parts.push_back(mesh_part(lathe({{r, kBodyTop}, {0.92 * r, kBodyTop + 0.012}, {0.70 * r, kBodyTop + 0.026}, {neck_r, shoulder_top}}, 5), 0, 0, 0, plastic, turn).with(clear));
  // 목 (둥근) · 흰 고리 · 빨간 스포츠 뚜껑 (원기둥은 위아래가 닫혀 있다)
  const double neck_top = kHeight - cap_h - ring_h;
  parts.push_back(cyl(0, 0, neck_r, shoulder_top - 0.004, neck_top - shoulder_top + 0.006, plastic, false).with(clear));
  parts.push_back(cyl(0, 0, 0.013, neck_top, ring_h, {0.93, 0.93, 0.90}, false).with({"plastic_1", 0.05, 0.4}));
  // 뚜껑 (실제 스포츠 뚜껑): 옆면은 손가락이 미끄러지지 않게 세로 홈이 촘촘히 (톱니 60 개, 0.4 mm), 아래에 따면 끊어지는 띠 (다리 여덟 개로 이어진 고리),
  //   윗면은 가장자리가 둥글게 내려간 판. 빨강은 사출 플라스틱의 약한 광택
  const Color red = v.shade({0.85, 0.08, 0.06}, 0.04);
  const Surface cap_plastic{"plastic_1", 0.02, 0.5};
  const double band_h = 0.0035, grip_h = cap_h - band_h;
  const auto knurl = [](double angle, double) {
    const double f = angle * 60.0 / 6.283185307179586;
    return 1.0 - 0.035 * (1.0 - std::abs(2.0 * (f - std::floor(f)) - 1.0));  // 톱니 (날카로운 마루)
  };
  parts.push_back(mesh_part(wrapped_prism(cap_r, cap_r, grip_h - 0.001, 120, knurl), 0, 0, kHeight - grip_h, red).with(cap_plastic));
  parts.push_back(mesh_part(lathe({{cap_r, kHeight - 0.001}, {cap_r * 0.97, kHeight - 0.0002}, {cap_r * 0.9, kHeight}, {0.0, kHeight}}, 48), 0, 0, 0, red).with(cap_plastic));
  const auto bridges = [](double angle, double t) {  // 띠와 뚜껑 사이 틈: 다리 여덟 곳만 이어져 있다
    const double f = angle * 8.0 / 6.283185307179586, g = f - std::floor(f);
    return (t > 0.75 && g > 0.12) ? 0.93 : 1.0;
  };
  parts.push_back(mesh_part(wrapped_prism(cap_r * 1.02, cap_r * 1.02, band_h, 96, bridges), 0, 0, kHeight - cap_h, red).with(cap_plastic));
  parts.push_back(mesh_part(lathe({{0.0, kHeight - cap_h}, {cap_r * 1.02, kHeight - cap_h}}, 48), 0, 0, 0, red).with(cap_plastic));  // 띠 아랫면 (목에 걸친 고리)
  // 든 음료 (서 있을 때): 몸통 안쪽 5각 기둥
  if (fill > 0.0) {
    const double level = body * std::clamp(fill, 0.0, 1.0), inner = 0.85 * r;
    parts.push_back(mesh_part(lathe({{0.0, kBase}, {inner, kBase}, {inner, kBase + level}, {0.0, kBase + level}}, 5), 0, 0, 0, {0.55, 0.75, 0.90}, turn)
                        .with({"plastic_1", 0.05, 1.0, 0.4}).rough(roughness::kGlass));
  }
  // 충돌: 몸통 원기둥 + 목 · 뚜껑
  parts.push_back(hidden(cyl(0, 0, r * 0.95, 0.0, shoulder_top, plastic)));
  parts.push_back(hidden(cyl(0, 0, cap_r, shoulder_top, kHeight - shoulder_top, plastic)));
  return parts;
}

}  // namespace srf_simulator
