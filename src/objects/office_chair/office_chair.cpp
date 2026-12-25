#include "srf_simulator/objects/office_chair/office_chair.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr Wear kWear{6.0, 1.5, 3.0, 0.0, 0.05};  // 가구의 자국, 메시는 안 찌그러뜨린다 (방석은 제 모양으로 눌려 있다)

// 받침 다리 하나 (+x 로 뻗는다): 가운데가 두껍고 끝으로 가늘어지는 사출 다리
std::shared_ptr<const Mesh> leg() {
  Mesh out = *warped(*sweep(bezier({0.03, 0, 0.098}, {0.13, 0, 0.104}, {0.23, 0, 0.088}, {0.305, 0, 0.064}, 6), rounded_rect_section(0.02, 0.014, 0.009, 2)), [](Vec3f p) {
    const double thin = 1.15 - 1.5 * p[0];
    return Vec3f{p[0], p[1] * thin, p[2]};
  });
  smooth_normals(out, 1.0);
  return std::make_shared<const Mesh>(std::move(out));
}
}  // namespace

OfficeChair::OfficeChair(double seat_height, unsigned seed, Piece piece) : Solid(worn(make_parts(seat_height, seed, piece), seed, kWear), 9.0) {}

std::vector<SolidPart> OfficeChair::make_parts(double seat_height, unsigned seed, Piece piece) {
  Variation v(seed);
  const double sh = v.jitter(seat_height, 0.05), recline = v.uniform(-0.03, 0.02), whole_spin = v.uniform(0.0, 2.0 * kPi / 5.0);
  const bool whole = piece == Piece::Whole;
  const double spin = whole ? whole_spin : 0.0;  // 파일의 캐스터는 다섯이고 자리가 정해져 있다
  const int nlegs = seed % 2 == 0 || !whole ? 5 : 4, back_style = static_cast<int>(seed % 3);  // 받침 둘 × 등받이 셋: 이어진 seed 여섯의 윤곽이 모두 다르다
  // 천의 색 갈래: 검정 · 회색 · 남색 · 풀색 · 벽돌색. 덧댄 색은 주황 (사진의 의자) 이거나 같은 천
  const Color cloths[] = {{0.18, 0.18, 0.19}, {0.42, 0.43, 0.45}, {0.13, 0.19, 0.34}, {0.2, 0.32, 0.24}, {0.42, 0.16, 0.12}};
  const Color fabric = v.shade(cloths[v.pick(5)], 0.08), accent = back_style == 0 ? v.shade({0.85, 0.33, 0.05}, 0.06) : fabric;
  const bool pale = v.chance(0.25), polished = v.chance(0.4);  // 흰 사출 부품 · 알루미늄 받침
  const Color plastic_color = pale ? Color{0.55, 0.55, 0.54} : Color{0.09, 0.09, 0.1}, dark{0.08, 0.08, 0.085}, chrome{0.78, 0.79, 0.81};
  const Surface cloth{v.chance(0.4) ? "fabric_4" : "fabric_3", 0.3, 0.0}, net{"mesh_fabric", 0.08, 0.05}, plastic{"plastic_1", 0.2, 0.45}, rubber{"rubber", 0.05, 0.2};
  const Surface alloy{"brushed_metal", 0.15, 0.85};
  const Color seam{fabric[0] * 0.6, fabric[1] * 0.6, fabric[2] * 0.6};
  std::vector<SolidPart> parts;
  const Surface hood{"plastic_1", 0.2, 0.4};
  if (piece == Piece::Wheel) {  // 두 짝 바퀴: 원점 = 축의 가운데, 축이 y. 두 짝은 따로 돌아 제자리에서 돌 때 안 끌린다: 부딪히는 모양은 한 점으로 닿는 구
    Pile tyres, caps;
    for (const double side : {-0.013, 0.013}) tyres.add(tyre(0.026, 0.009, 0.012, 12), 0, side, 0), caps.add(tube({{0, -0.0072, 0}, {0, 0.0072, 0}}, 0.0135, 12), 0, side, 0);
    return {tyres.part({0.6, 0.6, 0.58}, rubber), caps.part(dark, hood), hidden(sphere(0, 0, 0.026, 0, dark))};
  }
  if (piece == Piece::Caster) {  // 목 (원점 위 세로축) 과 덮개: 바퀴 축은 목에서 1.8 cm 뒤에 있어 끌면 저절로 돌아선다
    Pile cover;
    cover.add(pad(0.024, 0.0035, 0.018, 0.0035, 0.02), -0.018, 0, 0.034).add(extrude({{-0.024, 0.032}, {0.024, 0.032}, {0.018, 0.049}, {0.0, 0.055}, {-0.018, 0.049}}, 0.017), -0.018, 0, 0);
    return {cover.part(dark, hood), mesh_part(tube({{0, 0, 0.045}, {0, 0, 0.066}}, 0.0055, 10), 0, 0, 0, chrome).with(alloy).metal(), hidden(box(-0.01, 0, 0.02, 0.012, 0.053, 0.007, dark))};
  }
  // 받침: 허브 · 다리 · 두 짝 바퀴 (바퀴마다 돌아간 방향이 다르다)
  Pile base, wheels, hoods, steel, stand;  // steel = 앉는 판 쪽, stand = 받침 쪽
  base.add(lathe({{0.0, 0.082}, {0.042, 0.082}, {0.05, 0.09}, {0.05, 0.112}, {0.04, 0.124}, {0.034, 0.126}, {0.0, 0.126}}, 28));
  for (int k = 0; k < nlegs; ++k) {
    const double a = spin + 2.0 * kPi * k / nlegs, x = 0.3 * std::cos(a), y = 0.3 * std::sin(a), turn = v.uniform(0.0, 2.0 * kPi), c = std::cos(turn), s = std::sin(turn);
    base.add(leg(), 0, 0, 0, a);
    if (!whole) continue;
    for (const double side : {-0.013, 0.013}) {
      wheels.add(tyre(0.026, 0.009, 0.012, 12), x - s * side, y + c * side, 0.026, turn);
      hoods.add(tube({{0, -0.0072, 0}, {0, 0.0072, 0}}, 0.0135, 12), x - s * side, y + c * side, 0.026, turn);
    }
    hoods.add(pad(0.024, 0.0035, 0.018, 0.0035, 0.02), x, y, 0.034, turn);
    hoods.add(extrude({{-0.024, 0.032}, {0.024, 0.032}, {0.018, 0.049}, {0.0, 0.055}, {-0.018, 0.049}}, 0.017), x, y, 0, turn);
    stand.add(tube({{x, y, 0.045}, {x, y, 0.066}}, 0.0055, 10));
  }
  parts.push_back(polished ? base.part(chrome, alloy).metal() : base.part(plastic_color, plastic));
  if (whole) parts.push_back(wheels.part({0.6, 0.6, 0.58}, rubber)), parts.push_back(hoods.part(dark, hood));
  // 가스 실린더: 겉통 · 고무 고리 · 크롬 봉
  parts.push_back(mesh_part(lathe({{0.028, 0.12}, {0.028, 0.215}, {0.031, 0.218}, {0.031, 0.226}, {0.016, 0.228}}, 24), 0, 0, 0, dark).with(hood));
  stand.add(tube({{0, 0, 0.2}, {0, 0, sh - 0.105}}, 0.014, 18));
  parts.push_back(stand.part(chrome, alloy).metal());
  if (piece == Piece::Base) {
    parts.push_back(hidden(cyl(0, 0, 0.3, 0.064, 0.05, dark)));
    parts.push_back(hidden(cyl(0, 0, 0.03, 0.114, sh - 0.23, dark)));
    return parts;
  }
  if (piece == Piece::Seat) parts.clear();
  // 기구: 판 · 기울기 손잡이 (바퀴) · 높이 손잡이 (막대)
  Pile works;
  works.add(rounded_box(0.115, 0.08, 0.02, 0.008, 1), -0.01, 0, sh - 0.104).add(rounded_box(0.17, 0.014, 0.008, 0.004, 1), 0, 0.1, sh - 0.094).add(rounded_box(0.17, 0.014, 0.008, 0.004, 1), 0, -0.1, sh - 0.094);
  works.add(lathe({{0.0, 0.0}, {0.022, 0.0}, {0.026, 0.006}, {0.026, 0.03}, {0.02, 0.036}, {0.0, 0.036}}, 12), 0.105, 0, sh - 0.106, 0.0, kPi / 2.0);
  for (const double side : {-1.0, 1.0}) {
    if (side > 0.0 && back_style == 2) continue;  // 싼 의자는 손잡이가 하나
    steel.add(tube({{0.03 * side, side * 0.07, sh - 0.104}, {0.03 * side, side * 0.19, sh - 0.108}, {0.03 * side, side * 0.225, sh - 0.112}}, 0.0045, 8));
    works.add(rounded_box(0.016, 0.028, 0.0045, 0.004, 1), 0.03 * side, side * 0.24, sh - 0.113);
  }
  for (const double x : {-0.12, 0.12}) for (const double y : {-0.1, 0.1}) steel.add(bolt(0.006), x, y, sh - 0.103, 0, kPi);
  parts.push_back(works.part(dark, hood));
  parts.push_back(steel.part(chrome, alloy).metal());
  // 앉는 판: 사출 판 위의 방석. 앞은 무릎 뒤가 안 눌리게 굽어 내려가고, 가운데는 앉은 만큼 꺼졌다
  const double sag = v.uniform(0.006, 0.014), fall = v.uniform(0.012, 0.024);
  const auto round_off = [](double u, double w) { return 1.0 - 0.11 * std::pow(std::fabs(u * w), 3.0); };  // 위에서 본 귀를 둥글린다 (u · w = 가운데 0, 가장자리 1)
  const auto sit = [=](Vec3f p) {
    const double k = round_off(p[0] / 0.245, p[1] / 0.24);
    p[0] *= k, p[1] *= k;
    const double forward = std::max(0.0, p[0] - 0.08) / 0.165, dip = std::exp(-(p[0] + 0.03) * (p[0] + 0.03) / 0.018 - p[1] * p[1] / 0.022);
    return Vec3f{p[0], p[1], p[2] - fall * forward * forward - (p[2] > 0.0 ? sag * dip : 0.0)};
  };
  parts.push_back(mesh_part(pad(0.232, 0.226, 0.012, 0.012, 0.06, sit), 0.02, 0, sh - 0.082, plastic_color).with(plastic));
  parts.push_back(mesh_part(pad(0.245, 0.24, 0.034, 0.03, 0.04, sit), 0.02, 0, sh - 0.037, fabric).with(cloth));
  {
    std::vector<Vec3f> hem;  // 방석 둘레의 솔기
    for (int k = 0; k <= 32; ++k) {
      const double a = 2.0 * kPi * k / 32.0, cx = std::cos(a), cy = std::sin(a);
      const Vec3f p = sit({std::clamp(1.4 * cx, -1.0, 1.0) * 0.2455, std::clamp(1.4 * cy, -1.0, 1.0) * 0.2405, -0.002});
      hem.push_back({0.02 + p[0], p[1], sh - 0.037 + p[2]});
    }
    parts.push_back(mesh_part(sweep(hem, circle_section(0.0028, 4), {0, 0, 1}, false), 0, 0, 0, seam).with(cloth));
  }
  // 등받이: 높이 h (앉는 면에서) 의 뒤로 물러난 거리. 허리 (15 cm) 가 앞으로 나온다
  const double back_top = back_style == 2 ? 0.33 : 0.57;
  const auto lean = [=](double h) { return -0.247 + 0.014 * std::exp(-(h - 0.15) * (h - 0.15) / 0.0081) - (0.045 + 1.6 * recline) * std::pow(std::max(0.0, h - 0.1) / 0.47, 1.3); };
  const auto shell = [=](double y, double h, double out) { return Vec3f{lean(h) + 0.9 * y * y + out, y, sh + h}; };  // 어깨를 감싸며 앞으로 휜다
  const double low = 0.05, half = 0.215, middle = (low + back_top) / 2.0, tall = (back_top - low) / 2.0;
  Pile frame, back, screws;
  const auto panel = [&](double hy, double from, double to, double thick, double out, double cell, const std::function<double(double, double)>& relief = {}) {
    return pad(thick, hy, (to - from) / 2.0, thick, cell, [=](Vec3f p) {
      const double k = round_off(p[1] / hy, 2.0 * p[2] / (to - from)), h = p[2] * k + (from + to) / 2.0;
      return shell(p[1] * k, h, out + p[0] + (relief && p[0] > 0.0 ? relief(p[1], h) : 0.0));
    });
  };
  if (back_style == 1) {  // 두꺼운 천 등받이: 가로로 누빈 골, 뒤는 사출 판
    const double pitch = v.uniform(0.07, 0.11);
    back.add(panel(half, low, back_top, 0.022, 0.004, 0.034, [=](double y, double h) { return -0.006 * std::pow(std::fabs(std::cos(kPi * (h - low) / pitch)), 12.0) * (std::fabs(y) < 0.2 ? 1.0 : 0.0); }));
    frame.add(panel(half - 0.012, low + 0.012, back_top - 0.012, 0.007, -0.024, 0.08));
  } else {  // 그물 등받이: 관 테 + 그물 + 허리 받침
    std::vector<Vec3f> loop;
    for (int k = 0; k <= 40; ++k) {
      const double a = 2.0 * kPi * k / 40.0, cy = std::cos(a), ch = std::sin(a);
      loop.push_back(shell(std::copysign(std::pow(std::fabs(cy), 0.4), cy) * (half - 0.012), middle + std::copysign(std::pow(std::fabs(ch), 0.4), ch) * (tall - 0.012), 0.0));
    }
    frame.add(sweep(loop, rounded_rect_section(0.012, 0.014, 0.008, 2), {1, 0, 0}, false));
    parts.push_back(mesh_part(panel(half - 0.016, low + 0.012, back_top - 0.014, 0.003, 0.004, 0.045), 0, 0, 0, fabric).with(net));
    frame.add(panel(0.13, 0.12, 0.2, 0.008, -0.018, 0.03));
    if (back_style == 0) {  // 위쪽의 천 판 (덧댄 색)
      back.add(panel(half - 0.006, 0.35, back_top, 0.018, 0.004, 0.036));
      frame.add(bar(shell(-half + 0.02, 0.35, 0.0), shell(half - 0.02, 0.35, 0.0), 0.008, 0.008));
    }
  }
  if (back_style != 2) parts.push_back(back.part(accent, cloth));
  // 등받이 기둥: 앉는 판 아래에서 뒤로 돌아 올라간다
  frame.add(sweep(bezier({-0.08, 0, sh - 0.1}, {-0.26, 0, sh - 0.11}, {-0.315, 0, sh - 0.06}, {lean(0.2) - 0.032, 0, sh + 0.2}, 10), rounded_rect_section(0.034, 0.011, 0.008, 2), {1, 0, 0}));
  for (const double h : {0.13, 0.18}) for (const double y : {-0.018, 0.018}) screws.add(bolt(0.0055), lean(h) - 0.041 - (h < 0.15 ? 0.008 : 0.0), y, sh + h, 0, -kPi / 2.0);
  parts.push_back(screws.part(chrome, alloy).metal());
  // 팔걸이 (대부분 있다): 바깥 통 · 높낮이 봉 · 단추 · 우레탄 패드
  if (v.chance(0.8)) {
    const double rise = v.uniform(0.15, 0.2), toe = v.uniform(-0.12, 0.12);
    Pile rests;
    for (const double side : {-1.0, 1.0}) {
      frame.add(sweep(bezier({-0.01, side * 0.1, sh - 0.092}, {-0.01, side * 0.24, sh - 0.094}, {-0.01, side * 0.275, sh - 0.08}, {-0.01, side * 0.275, sh - 0.02}, 7), rounded_rect_section(0.024, 0.009, 0.006, 2), {1, 0, 0}));
      frame.add(bar({-0.01, side * 0.275, sh - 0.03}, {-0.01, side * 0.275, sh + 0.09}, 0.0155, 0.024, 0.008));
      frame.add(bar({-0.01, side * 0.275, sh + 0.08}, {-0.01, side * 0.275, sh + rise - 0.01}, 0.0105, 0.018, 0.005));
      frame.add(rounded_box(0.011, 0.004, 0.007, 0.003, 1), -0.01, side * 0.292, sh + 0.075);
      rests.add(pad(0.122, 0.042, 0.013, 0.013, 0.03, [](Vec3f p) { return Vec3f{p[0], p[1] * (1.0 - 0.9 * std::max(0.0, p[0])), p[2] - 0.6 * p[0] * p[0] * (p[2] > 0 ? 1.0 : 0.0)}; }), 0.015, side * 0.272, sh + rise, side * toe);
    }
    parts.push_back(rests.part({0.1, 0.1, 0.105}, {"plastic_1", 0.1, 0.2}));
  }
  parts.push_back(frame.part(plastic_color, plastic));
  // 충돌: 받침 원판 · 앉는 판 · 등받이 (보이지 않는 단순한 모양)
  if (whole) parts.push_back(hidden(cyl(0, 0, 0.31, 0.0, 0.11, dark)));
  parts.push_back(hidden(box(0.02, 0, 0.245, 0.24, sh - 0.11, 0.11, fabric)));
  parts.push_back(hidden(box(-0.27, 0, 0.03, 0.22, sh, back_top, fabric)));
  return parts;
}

}  // namespace srf_simulator
