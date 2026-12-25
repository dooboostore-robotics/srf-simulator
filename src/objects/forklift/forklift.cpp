#include "srf_simulator/objects/forklift/forklift.hpp"

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr Wear kWear{4.0, 0.6, 1.5, 0.0, 0.04};
const Color kBlack{0.1, 0.1, 0.11}, kSteel{0.55, 0.56, 0.58}, kBareSteel{0.3, 0.29, 0.28};
const Surface kPaint{"metal_2", 1.2, 0.5, 1.0, 0.3}, kRubber{"rubber", 0.2, 0.1}, kPlastic{"plastic_1", 0.4, 0.3}, kBare{"brushed_metal", 0.3, 0.7};
}  // namespace

Forklift::Forklift(double width, double height, unsigned seed) : Solid(worn(make_parts(width, height, seed), seed, kWear), 2700.0) {}

std::vector<SolidPart> Forklift::make_parts(double width, double height, unsigned seed) {
  Variation sizes(seed + 1000U);  // 크기는 따로 뽑는다
  height = sizes.size(height, {2.0, 2.08, 2.15, 2.25});  // m, 이 급의 지붕 · 내린 마스트 높이
  const double tail_out = sizes.uniform(0.0, 0.12);       // 평형추가 뒤로 더 나온 만큼 (1.3 – 1.8 t)
  Variation v(seed);
  const Color paints[] = {{0.72, 0.42, 0.04}, {0.6, 0.13, 0.05}, {0.1, 0.25, 0.42}, {0.15, 0.32, 0.16}, {0.62, 0.55, 0.1}};
  const Color paint = v.shade(paints[(seed + 5U - seed / 5U % 5U) % 5U], 0.06), gray = v.shade({0.2, 0.21, 0.22}, 0.1);  // 이어진 번호는 색이 다르다
  const bool gray_tail = v.chance(0.6), stripes = v.chance(0.5), high_seat = v.chance(0.5), spot = v.chance(0.5);
  const int roof = static_cast<int>(seed % 3), tail = static_cast<int>(seed / 3 % 2);
  const double hw = width / 2.0, front = 0.45, rear = -0.72, big = 0.228, small = 0.203;  // 축 자리, 18×7-8 · 16×6-8 솔리드 타이어의 반지름
  std::vector<SolidPart> parts;
  Pile body, dark, black, steel, rail;

  // 평형추: 뒤가 둥근 주물. 옆모습 두 가지
  constexpr double arch = 0.47;  // 뒷바퀴 위
  const std::vector<Vec2f> round_tail{{-0.45, arch}, {-0.45, 0.98}, {-0.78, 0.98}, {-0.92, 0.93}, {-1.0, 0.8}, {-1.03, 0.6}, {-1.024, arch}};
  const std::vector<Vec2f> square_tail{{-0.45, arch}, {-0.45, 1.02}, {-0.86, 1.02}, {-0.95, 0.97}, {-1.02, 0.62}, {-1.02, arch}};
  const auto out = [=](double x) { return x < -0.93 ? x - tail_out : x; };
  Pile& weight = gray_tail ? dark : body;
  const Mesh block = *extrude(tail == 0 ? round_tail : square_tail, 1.0);  // 폭은 뒤로 갈수록 좁다
  weight.add(extrude({{out(-1.02), arch + 0.01}, {out(-1.0), 0.27}, {out(-0.96), 0.2}, {-0.945, 0.2}, {-0.945, arch + 0.01}}, hw - 0.09));  // 뒷바퀴 뒤로 내려온 자락
  weight.add(extrude({{-0.95, 0.2}, {-0.45, 0.2}, {-0.45, arch + 0.01}, {-0.95, arch + 0.01}}, 0.2));  // 두 바퀴 사이 (바퀴가 꺾일 자리는 비운다)
  weight.add(warped(block, [=](Vec3f p) { return Vec3f{out(p[0]), p[1] * (hw - 0.02 - 0.5 * std::pow(std::max(0.0, -0.6 - p[0]), 2.0)), p[2]}; }));
  for (const double y : {-0.3, 0.0, 0.3}) black.add(grid_box(0.006, 0.11, 0.022, 1.0), out(tail == 0 ? -1.022 : -1.018), y, 0.52);  // 환기 구멍
  black.add(grid_box(0.05, 0.05, 0.03, 1.0), out(-1.02), 0, 0.3);  // 견인 핀 자리
  steel.add(tube({{out(-1.045), 0, 0.25}, {out(-1.045), 0, 0.38}}, 0.012, 10));
  // 배터리 덮개 (운전석 받침) · 옆 문의 틈 · 손잡이
  body.add(rounded_box(0.29, hw - 0.03, 0.3, 0.035, 2), -0.18, 0, 0.62);
  for (const double side : {-1.0, 1.0}) {
    black.add(grid_box(0.24, 0.004, 0.004, 1.0), -0.18, side * (hw - 0.029), 0.42).add(grid_box(0.24, 0.004, 0.004, 1.0), -0.18, side * (hw - 0.029), 0.8);
    for (const double x : {-0.42, 0.06}) black.add(grid_box(0.004, 0.004, 0.19, 1.0), x, side * (hw - 0.029), 0.61);
    black.add(rounded_box(0.05, 0.012, 0.014, 0.006, 1), -0.18, side * (hw - 0.022), 0.74);
    for (const double x : {-0.38, 0.02}) steel.add(bolt(0.008), x, side * (hw - 0.03), 0.38, 0, 0, -side * kPi / 2.0);
  }
  // 바닥판 · 발판 · 앞 가리개 · 앞바퀴 덮개
  dark.add(grid_box(0.55, hw - 0.16, 0.1, 2.0), 0.1, 0, 0.3);
  black.add(grid_box(0.24, hw - 0.1, 0.012, 2.0), 0.31, 0, 0.49);
  for (int i = 0; i < 7; ++i) black.add(grid_box(0.21, 0.006, 0.003, 1.0), 0.31, -0.3 + 0.1 * i, 0.504);  // 미끄럼 막이 골
  for (const double side : {-1.0, 1.0}) {
    dark.add(grid_box(0.13, 0.06, 0.014, 1.0), 0.13, side * (hw - 0.08), 0.26);
    body.add(sweep(arc({0, 0, 0}, big + 0.05, 0.15 * kPi, 0.95 * kPi, 10), rounded_rect_section(0.012, 0.095, 0.008, 2)), front, side * (hw - 0.1), big, 0, 0, kPi / 2.0);
  }
  body.add(extrude({{0.55, 0.3}, {0.68, 0.3}, {0.68, 0.62}, {0.64, 1.02}, {0.55, 1.02}}, hw - 0.17));
  black.add(rounded_box(0.09, hw - 0.2, 0.06, 0.03, 1), 0.56, 0, 1.05);  // 계기판
  black.add(rounded_box(0.012, 0.07, 0.045, 0.008, 1), 0.49, -0.22, 1.13, 0, -0.35);
  // 뒷바퀴 집
  for (const double side : {-1.0, 1.0}) {
    black.add(sweep(arc({0, 0, 0}, small + 0.045, 0.06 * kPi, 0.94 * kPi, 10), rounded_rect_section(0.008, 0.08, 0.004, 1)), rear, side * (hw - 0.1), small, 0, 0, kPi / 2.0);
  }
  // 의자
  const double sit = high_seat ? 1.0 : 0.96;
  black.add(grid_box(0.17, 0.18, (sit - 0.9) / 2.0, 1.0), -0.17, 0, (sit + 0.9) / 2.0);
  black.add(pad(0.22, 0.23, 0.05, 0.045, 0.08, [](Vec3f p) { return Vec3f{p[0], p[1], p[2] + (p[2] > 0 ? 0.25 * p[1] * p[1] : 0.0)}; }), -0.17, 0, sit + 0.04);
  black.add(pad(0.045, 0.22, high_seat ? 0.3 : 0.22, 0.04, 0.08, [](Vec3f p) { return Vec3f{p[0] + (p[0] > 0 ? 0.5 * p[1] * p[1] : 0.0), p[1] * (1.0 - 0.5 * std::max(0.0, p[2])), p[2]}; }), -0.4, 0, sit + (high_seat ? 0.36 : 0.28), 0, -0.14);
  for (const double y : {-0.26, 0.26}) black.add(rounded_box(0.11, 0.02, 0.018, 0.012, 1), -0.22, y, sit + 0.17);
  // 핸들 · 기둥 · 레버
  steel.add(tube({{0.53, 0, 0.98}, {0.3, 0, 1.19}}, 0.018, 12));
  black.add(ring(0.15, 0.013, 20), 0.29, 0, 1.2, 0, -0.74);
  for (int k = 0; k < 3; ++k) {
    const double a = 2.0 * kPi * k / 3.0, cy = 0.145 * std::sin(a), cx = 0.145 * std::cos(a);
    black.add(tube({{0.29, 0, 1.2}, {0.29 + cx * std::cos(0.74), cy, 1.2 + cx * std::sin(0.74)}}, 0.009, 6));
  }
  black.add(lumpy_sphere(0.02, 0.0, 1, 4), 0.29 - 0.145 * std::cos(0.74), 0.0, 1.235 - 0.145 * std::sin(0.74));
  for (int i = 0; i < 3; ++i) {
    steel.add(tube({{0.52, -0.2 - 0.06 * i, 1.08}, {0.45, -0.2 - 0.06 * i, 1.24}}, 0.005, 6));
    black.add(lumpy_sphere(0.016, 0.0, 1, 4), 0.45, -0.2 - 0.06 * i, 1.25);
  }
  // 지붕: 기둥 넷 + 테 + 살 (가로 · 세로 · 두꺼운 판)
  const double top = height - 0.03, post = hw - 0.08;
  for (const double side : {-1.0, 1.0}) {
    rail.add(sweep({{0.6, side * (post - 0.06), 0.98}, {0.42, side * post, top - 0.12}, {0.36, side * post, top}}, rounded_rect_section(0.024, 0.032, 0.01, 2)));
    rail.add(sweep({{-0.52, side * post, 0.96}, {-0.56, side * post, top - 0.15}, {-0.5, side * post, top}}, rounded_rect_section(0.024, 0.032, 0.01, 2)));
    rail.add(bar({-0.52, side * post, top}, {0.38, side * post, top}, 0.024, 0.028, 0.01));
  }
  for (const double x : {-0.5, 0.36}) rail.add(bar({x, -post, top}, {x, post, top}, 0.024, 0.024, 0.01));
  if (roof == 0) for (int i = 0; i < 6; ++i) rail.add(bar({-0.49, post * (2.0 * (i + 1) / 7.0 - 1.0), top}, {0.35, post * (2.0 * (i + 1) / 7.0 - 1.0), top}, 0.007, 0.022, 0.003));
  if (roof == 1) for (int i = 0; i < 8; ++i) rail.add(bar({-0.4 + 0.095 * i, -post, top}, {-0.4 + 0.095 * i, post, top}, 0.007, 0.022, 0.003));
  if (roof == 2) for (int i = 0; i < 4; ++i) rail.add(grid_box(0.07, post, 0.01, 2.0), -0.35 + 0.19 * i, 0, top + 0.012, 0, 0.35);
  // 마스트: 바깥 · 안쪽 기둥 (ㄷ자 쇠), 가로대, 승강 실린더, 사슬, 기울임 실린더
  for (const double side : {-1.0, 1.0}) {
    rail.add(bar({0.775, side * 0.34, 0.07}, {0.775, side * 0.34, height - 0.05}, 0.045, 0.012, 0.004)).add(bar({0.735, side * 0.325, 0.07}, {0.735, side * 0.325, height - 0.05}, 0.008, 0.025, 0.003)).add(bar({0.815, side * 0.325, 0.07}, {0.815, side * 0.325, height - 0.05}, 0.008, 0.025, 0.003));
    steel.add(bar({0.785, side * 0.285, 0.09}, {0.785, side * 0.285, height}, 0.04, 0.012, 0.004));
    steel.add(tube({{0.74, side * 0.245, 0.1}, {0.74, side * 0.245, height - 0.12}}, 0.017, 12));
    black.add(tube({{0.74, side * 0.245, 0.1}, {0.74, side * 0.245, 1.15}}, 0.027, 14));
    black.add(bar({0.8, side * 0.12, 0.35}, {0.8, side * 0.12, height - 0.1}, 0.004, 0.012, 0.001));
    black.add(tube({{0.45, side * 0.27, 0.45}, {0.62, side * 0.27, 0.55}}, 0.026, 12));
    steel.add(tube({{0.62, side * 0.27, 0.55}, {0.75, side * 0.29, 0.62}}, 0.014, 10));
  }
  for (const double z : {0.13, 1.18, height - 0.07}) rail.add(bar({0.745, -0.34, z}, {0.745, 0.34, z}, 0.012, 0.04, 0.004));
  steel.add(bar({0.785, -0.285, height - 0.02}, {0.785, 0.285, height - 0.02}, 0.02, 0.025, 0.004));
  black.add(tube({{0.735, 0.02, 0.3}, {0.72, 0.03, 0.9}, {0.735, 0.02, 1.5}, {0.76, 0.02, height - 0.12}}, 0.009, 8));  // 유압 호스
  // 등: 앞 기둥의 전조등 · 뒤 등 · 경광등
  const auto lens = lathe({{0.05, 0.0}, {0.048, 0.008}, {0.03, 0.014}, {0.0, 0.016}}, 14);
  Pile white, red;
  for (const double side : {-1.0, 1.0}) {
    black.add(lathe({{0.0, 0.0}, {0.035, 0.0}, {0.057, 0.03}, {0.057, 0.055}, {0.05, 0.055}}, 14), 0.45, side * (post + 0.01), 1.6, 0, kPi / 2.0);
    white.add(lens, 0.502, side * (post + 0.01), 1.6, 0, kPi / 2.0);
    red.add(rounded_box(0.012, 0.03, 0.06, 0.008, 1), -0.6, side * post, 1.5);
  }
  if (spot) black.add(lathe({{0.0, 0.0}, {0.03, 0.0}, {0.045, 0.03}, {0.045, 0.05}, {0.0, 0.05}}, 16), -0.56, 0, top - 0.06, 0, -2.4);
  const double lamp = v.uniform(-0.25, 0.25);
  black.add(lathe({{0.0, 0.0}, {0.05, 0.0}, {0.05, 0.02}, {0.0, 0.02}}, 20), -0.46, lamp, top + 0.022);
  SolidPart beacon = mesh_part(lathe({{0.042, 0.0}, {0.042, 0.05}, {0.034, 0.068}, {0.0, 0.074}}, 20), -0.46, lamp, top + 0.042, {1.0, 0.55, 0.1}).with({.texture = "", .gloss = 0.8, .roughness = 0.25});
  beacon.emission = 0.5;
  parts.push_back(beacon);
  for (const double x : {0.0, 0.3}) for (const double side : {-1.0, 1.0}) steel.add(bolt(0.009), x - 0.05, side * (post + 0.024), top, 0, 0, -side * kPi / 2.0);

  parts.push_back(body.part(paint, kPaint));
  parts.push_back(dark.part(gray, kPaint));
  parts.push_back(rail.part({0.13, 0.13, 0.14}, kPaint));
  parts.push_back(black.part(kBlack, kPlastic));
  parts.push_back(steel.part(kSteel, kBare).metal());
  parts.push_back(white.part({0.95, 0.95, 0.9}, {.texture = "", .gloss = 0.9, .roughness = 0.15}));
  parts.push_back(red.part({0.75, 0.06, 0.05}, {.texture = "", .gloss = 0.8, .roughness = 0.2}));
  for (const double side : {-1.0, 1.0}) {
    scuffs(parts, v, 9, -0.45, 0.09, 0.36, 0.86, side * (hw - 0.0295), kBareSteel);
    scuffs(parts, v, 5, -0.6, -0.46, 0.5, 0.95, side * (hw - 0.0195), kBareSteel);
    scuffs(parts, v, 6, 0.74, 0.81, 0.1, 1.4, side * (0.352), kBareSteel);
  }
  if (stripes) {
    SolidPart warning = box(out(tail == 0 ? -1.029 : -1.021), 0, 0.002, 0.36, tail == 0 ? 0.62 : 0.4, 0.08, {1, 1, 1}, false).with({"hazard.png", 0.16, 0.3}).rough(0.35);
    warning.sensed = false;
    parts.push_back(warning);
  }

  // 부딪히는 모양: 보이는 만큼을 상자 · 원기둥으로. density = 배터리 · 주물이 든 자리일수록 무겁다 (무게 중심이 두 축 사이, 낮게 온다)
  const auto solid = [&](double x0, double x1, double y, double half, double z0, double z1, double density) {
    SolidPart part = hidden(box((x0 + x1) / 2.0, y, (x1 - x0) / 2.0, half, z0, z1 - z0, kBlack));
    part.density = density;
    parts.push_back(part);
  };
  solid(-1.02 - tail_out, -0.47, 0, hw - 0.05, arch, 1.0, 5.0);  // 평형추
  solid(-1.0 - tail_out, -0.945, 0, hw - 0.09, 0.2, arch, 5.0);
  solid(-0.945, -0.47, 0, 0.2, 0.2, arch, 5.0);
  solid(-0.47, 0.11, 0, hw - 0.03, 0.32, 0.92, 3.0);    // 배터리
  solid(0.11, 0.68, 0, hw - 0.17, 0.2, 0.5, 2.0);       // 바닥판
  solid(0.55, 0.68, 0, hw - 0.17, 0.5, 1.1, 0.5);       // 앞 가리개
  solid(-0.4, 0.05, 0, 0.23, 0.92, sit + 0.09, 0.2);    // 의자
  solid(-0.5, -0.38, 0, 0.22, sit + 0.09, sit + (high_seat ? 0.66 : 0.5), 0.2);
  solid(-0.53, 0.39, 0, post + 0.02, top - 0.028, top + 0.028, 0.5);  // 지붕
  for (const double side : {-1.0, 1.0}) {
    solid(0.725, 0.83, side * 0.315, 0.04, 0.07, height, 3.0);  // 마스트
    solid(-0.59, -0.5, side * post, 0.028, 0.96, top, 1.0);
    SolidPart pillar = hidden_rod({0.6, side * (post - 0.06), 0.98}, {0.4, side * post, top}, 0.03, kBlack);
    parts.push_back(pillar);
  }
  return parts;
}

ForkliftForks::ForkliftForks(double length, double spread, unsigned seed) : Solid(worn(make_parts(length, spread, seed), seed, kWear), 150.0) {}

std::vector<SolidPart> ForkliftForks::make_parts(double length, double spread, unsigned seed) {
  Variation sizes(seed + 2000U);
  length = sizes.size(length, {0.92, 1.0, 1.07, 1.15}), spread = sizes.size(spread, {0.42, 0.5, 0.58});  // m, 팔레트용 포크의 흔한 길이
  Variation v(seed);
  const double half = 0.05, thick = 0.035, wide = 0.45, tall = v.uniform(0.95, 1.2);  // 포크 단면 100 × 35 mm (ISO 2A 급의 흔한 크기)
  std::vector<SolidPart> parts;
  Pile forks, tips, frame, screws;
  for (const double y : {-spread / 2.0, spread / 2.0}) {
    forks.add(extrude({{0.0, 0.0}, {length - 0.02, 0.018}, {length, 0.024}, {length - 0.01, 0.031}, {0.45 * length, thick}, {0.0, thick}}, half), 0, y, 0);
    forks.add(bar({0.018, y, 0.0}, {0.018, y, 0.5}, 0.018, half, 0.004)).add(extrude({{0.03, 0.03}, {0.075, 0.034}, {0.034, 0.075}}, half - 0.002), 0, y, 0);  // 굽이의 살
    tips.add(extrude({{length - 0.12, 0.0145}, {length - 0.02, 0.0175}, {length + 0.001, 0.024}, {length - 0.01, 0.0318}, {length - 0.12, 0.0338}}, half + 0.0006), 0, y, 0);  // 끝의 칠
    for (const double z : {0.11, 0.45}) forks.add(rounded_box(0.03, half + 0.006, 0.03, 0.006, 1), 0.004, y, z);
    screws.add(lathe({{0.0, 0.0}, {0.012, 0.0}, {0.012, 0.035}, {0.0, 0.035}}, 12), 0.0, y, 0.48);
  }
  for (const double z : {0.11, 0.45}) frame.add(bar({-0.025, -wide, z}, {-0.025, wide, z}, 0.018, 0.045, 0.004));
  for (const double y : {-0.22, 0.22}) frame.add(bar({-0.035, y, 0.08}, {-0.035, y, 0.48}, 0.02, 0.02, 0.004));
  // 짐 등받이: 테 + 세로살
  frame.add(sweep({{-0.02, -wide + 0.02, 0.44}, {-0.02, -wide + 0.02, tall}, {-0.02, wide - 0.02, tall}, {-0.02, wide - 0.02, 0.44}}, rounded_rect_section(0.016, 0.016, 0.005, 2), {1, 0, 0}));
  const int bars = 3 + v.pick(4);
  for (int i = 1; i <= bars; ++i) frame.add(bar({-0.02, (wide - 0.02) * (2.0 * i / (bars + 1) - 1.0), 0.48}, {-0.02, (wide - 0.02) * (2.0 * i / (bars + 1) - 1.0), tall}, 0.008, 0.012, 0.003));
  for (const double y : {-wide + 0.03, -0.1, 0.1, wide - 0.03}) for (const double z : {0.11, 0.45}) screws.add(bolt(0.009), -0.007, y, z, 0, kPi / 2.0);
  parts.push_back(forks.part({0.15, 0.15, 0.16}, {"metal_2", 0.4, 0.4, 1.0, 0.4}));
  parts.push_back(tips.part(v.chance(0.5) ? Color{0.7, 0.55, 0.06} : Color{0.55, 0.1, 0.06}, {"metal_2", 0.4, 0.3, 1.0, 0.4}));
  parts.push_back(frame.part(kBlack, {"metal_2", 0.6, 0.4, 1.0, 0.3}));
  parts.push_back(screws.part(kSteel, kBare).metal());
  for (const double y : {-spread / 2.0, spread / 2.0}) {
    parts.push_back(hidden(box(length / 2.0, y, length / 2.0, half, 0.0, thick, kBlack)));
    parts.push_back(hidden(box(0.018, y, 0.018, half, thick, 0.465, kBlack)));
  }
  parts.push_back(hidden(box(-0.027, 0, 0.02, wide, 0.065, 0.43, kBlack)));
  SolidPart rest = hidden(box(-0.02, 0, 0.016, wide, 0.495, tall - 0.48, kBlack));  // 살 사이의 틈은 막힌 것으로 친다
  rest.density = 0.3;
  parts.push_back(rest);
  return parts;
}

ForkliftWheel::ForkliftWheel(double radius, double width)
    : Solid(
          [&] {
            const double hub = 0.51 * radius;
            return std::vector<SolidPart>{mesh_part(tyre(radius, width / 2.0, hub), 0, 0, 0, {0.6, 0.6, 0.58}).with(kRubber), mesh_part(rim(hub + 0.002, 0.93 * width / 2.0), 0, 0, 0, {0.58, 0.58, 0.56}).with(kPaint),
                                          hidden(lying(SolidShape::Cylinder, 0, 0, 0, radius, width, kPi / 2.0, kBlack))};
          }(),
          30.0) {}

}  // namespace srf_simulator
