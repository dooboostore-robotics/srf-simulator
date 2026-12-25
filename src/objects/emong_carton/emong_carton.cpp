#include "srf_simulator/objects/emong_carton/emong_carton.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

EmongCarton::EmongCarton(Flavor flavor, bool crushed, unsigned seed, bool brand) : Solid(worn(brand ? make_parts(flavor, crushed, seed) : unbranded(make_parts(flavor, crushed, seed), seed), seed, Wear::item()), 0.010) {  // 빈 팩 10 g
  graspable = true;
}

EmongCarton::Shape EmongCarton::shape(bool crushed, unsigned seed) {
  srf_engine::Random random(seed);
  Shape s;
  if (!crushed) {  // 멀쩡한 팩도 손에 쥐어 조금 부풀거나 눌린다: 세로 ±3 % · 앞뒤 판 ±1°
    s.depth = random.jitter(kDepth, 0.03);
    s.bend = random.uniform(-0.017, 0.017);
    return s;
  }
  s.depth = kDepth * random.uniform(0.5, 0.7);      // 37 mm → 50 ~ 70 %
  s.body = kBodyHeight * random.uniform(0.85, 0.95);
  s.bend = random.uniform(-0.15, 0.15);              // ±8.6°
  return s;
}

std::vector<SolidPart> EmongCarton::make_parts(Flavor flavor, bool crushed, unsigned seed) {
  const bool matcha = flavor == Flavor::Matcha;
  const std::string name = matcha ? "matcha_emong_190ml" : "choco_emong_190ml";
  const auto [D, H, bend] = shape(crushed, seed);
  const double W = kWidth, e = 0.0004, inset = crushed ? 0.0065 : 0.003;  // 그림 판은 몸통 상자 겉에서 0.4 mm 밖 (몸통은 안으로 — 판이 접혀 들어가도 속이 비치지 않게)
  Variation v(seed + 1U);
  const Color top = v.shade(matcha ? Color{0.33, 0.45, 0.22} : Color{0.40, 0.12, 0.09}, 0.04);  // 윗면: 초코 = 붉은 갈색, 말차 = 녹색 (제품 사진)
  const auto scaled_top = [&](double k) { return Color{top[0] * k, top[1] * k, top[2] * k}; };
  const Surface paper{"paper", 0.1, 0.25};
  std::vector<SolidPart> parts;
  // 몸통 상자 (윗면 · 밑면 · 옆 모서리가 닫힌다): 밑면은 접어 붙인 흰 종이
  parts.push_back(box(0, 0, D / 2.0 - inset, W / 2.0 - inset, 0.0008, H - 0.0008, {0.92, 0.91, 0.88}, false).with(paper));  // 바닥의 밑면 그림 판 위로 0.8 mm 띄운다
  // 접힌 자국 (실제 종이팩이 눌리는 모양): 종이판은 출렁이지 않고 곧은 접힘선에서 꺾여 평평한 면 둘이 된다.
  //   쥐어 짠 팩: 앞 · 뒤 판에 가로로 (± 25°) 접힌 선이 들어가고 (2.5 ~ 5 mm), 옆 판은 가운데 세로선으로 안으로 꺾인다.
  //   멀쩡한 팩: 모서리 · 가장자리 가까이 눌린 자국 0 ~ 2 개 (1 ~ 2 mm). 판 가장자리는 옆 판과 붙어 있다 (pin)
  const auto folds = [&](double w, bool front) {
    std::vector<Crease> c;
    if (crushed) {
      if (front) {
        const double z = v.uniform(-H * 0.25, H * 0.25), tilt = v.uniform(-0.45, 0.45) * w;
        c.push_back({{0, -w / 2, z - tilt / 2}, {0, w / 2, z + tilt / 2}, v.uniform(0.0025, 0.005), H * 0.35});
        if (v.chance(0.5)) c.push_back({{0, -w / 2, v.uniform(-H / 2, 0)}, {0, w / 2, v.uniform(0, H / 2)}, v.uniform(0.0015, 0.003), H * 0.2});
      } else {
        c.push_back({{0, v.uniform(-w * 0.1, w * 0.1), -H / 2}, {0, v.uniform(-w * 0.1, w * 0.1), H / 2}, v.uniform(0.002, 0.004), w * 0.6});
      }
    } else if (v.chance(0.35)) {
      const double y = v.chance(0.5) ? w / 2 - 0.006 : -w / 2 + 0.006, z = v.uniform(-H / 2 + 0.01, H / 2 - 0.01);
      c.push_back({{0, y, z}, {0, y, z + v.uniform(-0.01, 0.01)}, v.uniform(0.0008, 0.002), v.uniform(0.008, 0.015)});
    }
    return c;
  };
  // 네 옆면 그림 (밖에서 본 모습 — 그림 위 = 위)
  const auto face = [&](const std::string& image, double w, double x, double y, double yaw, bool front) {
    return mesh_part(creased(*image_grid(w, H, 12, 24), folds(w, front), 0.004), x, y, H / 2.0, {1, 1, 1}, yaw).with({image, 1.0, 0.25}).rough(roughness::kPlastic);
  };
  parts.push_back(face(name + "_front", W, D / 2.0 + e, 0.0, bend, true));
  parts.push_back(face(name + "_front", W, -D / 2.0 - e, 0.0, 3.14159265358979323846 - bend, true));
  parts.push_back(face(name + "_side", D, 0.0, W / 2.0 + e, 1.5707963267948966, false));
  parts.push_back(face(name + "_side", D, 0.0, -W / 2.0 - e, -1.5707963267948966, false));
  // 윗면 (맛 색) · 지붕 접합 핀
  parts.push_back(box(0, 0, D / 2.0 + e, W / 2.0 + e, H, kTop, top, false).with(paper));
  // 윗면 그림 (실물 사진 — 사용자가 준 초코에몽 윗면, 원근을 편 것: 붉은 갈색 판 · 날짜 인쇄 · 흰 빨대 구멍 · 위쪽 끝을 따라 눕힌 봉합 핀).
  //   말차에몽은 같은 윗면을 녹색으로 (윗면 사진이 없다). 그림 위 (+x) 쪽 끝을 따라 눕힌 핀은 모양으로도 도드라진다 (폭 5 mm, 두께 1.5 mm)
  parts.push_back(mesh_part(image_flat(D, W, true), 0, 0, H + kTop + 0.0001, {0.78, 0.78, 0.78}).with({name + "_top", 1.0, 0.15}).rough(roughness::kPlastic));
  // 봉합 핀 (윗면 끝): 눕혀 접힌 것 · 세워진 것 · 한쪽이 찢겨 짧은 것 (실제 팩마다 다르다)
  const int fin_state = v.pick(3);
  if (fin_state == 1) parts.push_back(box(D / 2.0 - 0.0028, 0, 0.0008, W * 0.48, H + kTop, 0.004, scaled_top(0.95), false, v.uniform(-0.02, 0.02)).with(paper));
  else if (fin_state == 2) parts.push_back(box(D / 2.0 - 0.0028, v.uniform(-W * 0.1, W * 0.1), 0.0025, W * 0.25, H + kTop, kFin, scaled_top(0.95), false, v.uniform(-0.02, 0.02)).with(paper));
  else parts.push_back(box(D / 2.0 - 0.0028, 0, 0.0025, W * 0.48, H + kTop, kFin, scaled_top(0.95), false, v.uniform(-0.02, 0.02)).with(paper));
  // 밑면 그림 (실물 사진 — 사용자가 준 흰 팩 밑면: 접혀 눕은 봉합 띠 · 귀가 접힌 비스듬한 선 · 인쇄 표시): 밝기만 담긴 그림에 이 팩의 색을 곱한다.
  //   옆면 판 아래 끝과 같은 높이 (바닥 z = 0) 에서 네 옆면 끝까지 덮는다 — 안으로 들어가 있으면 누운 팩에서 속 (몸통 상자) 이 턱처럼 보였다
  const Color bottom_color = scaled_top(1.7);
  parts.push_back(mesh_part(image_flat(D + 2.0 * e, W + 2.0 * e, false), 0, 0, 0.0, bottom_color).with({"emong_190ml_bottom", 1.0, 0.25}).rough(roughness::kPlastic));
  // 충돌: 상자 하나
  parts.push_back(hidden(box(0, 0, D / 2.0, W / 2.0, 0.0, H + kTop + kFin, top)));
  return parts;
}

}  // namespace srf_simulator
