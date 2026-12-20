#include "srf_simulator/objects/emong_carton/emong_carton.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

EmongCarton::EmongCarton(Flavor flavor, bool crushed, unsigned seed) : Solid(worn(make_parts(flavor, crushed, seed), seed, Wear::item()), 0.010) {  // 빈 팩 10 g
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
  parts.push_back(box(0, 0, D / 2.0 - inset, W / 2.0 - inset, 0.0, H, {0.92, 0.91, 0.88}, false).with(paper));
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
    return mesh_part(creased(*image_grid(w, H, 12, 24), folds(w, front), 0.004), x, y, H / 2.0, {1, 1, 1}, yaw).with({image, 1.0, 0.25});
  };
  parts.push_back(face(name + "_front", W, D / 2.0 + e, 0.0, bend, true));
  parts.push_back(face(name + "_front", W, -D / 2.0 - e, 0.0, 3.14159265358979323846 - bend, true));
  parts.push_back(face(name + "_side", D, 0.0, W / 2.0 + e, 1.5707963267948966, false));
  parts.push_back(face(name + "_side", D, 0.0, -W / 2.0 - e, -1.5707963267948966, false));
  // 윗면 (맛 색) · 지붕 접합 핀
  parts.push_back(box(0, 0, D / 2.0 + e, W / 2.0 + e, H, kTop, top, false).with(paper));
  // 봉합 핀: 윗면 가운데 선에서 한쪽으로 눕혀 접혔다 (폭 5 mm, 가로로 길게, 조금 비뚤게)
  const double fold = (v.chance(0.5) ? 1.0 : -1.0) * 0.0025;
  parts.push_back(box(fold, 0, 0.0025, W * 0.47, H + kTop, kFin, scaled_top(0.9), false, v.uniform(-0.03, 0.03)).with(paper));
  parts.push_back(box(fold * 2.0, 0, 0.0003, W * 0.47, H + kTop, kFin * 0.6, scaled_top(0.7), false).with(paper));  // 접힌 끝 (그늘진 모서리)
  // 빨대 구멍: 흰 원 (은박을 덮은 종이) — 핀 반대쪽, 한쪽 끝 가까이
  const double hole_x = -fold * 2.6, hole_y = (v.chance(0.5) ? 1.0 : -1.0) * W * 0.3;
  parts.push_back(cyl(hole_x, hole_y, 0.0035, H + kTop, 0.0002, {0.93, 0.93, 0.92}, false).with({"paper", 0.05, 0.4}));
  parts.push_back(cyl(hole_x, hole_y, 0.0028, H + kTop + 0.0002, 0.0001, {0.80, 0.80, 0.80}, false).with({"brushed_metal", 0.02, 0.9}));
  // 밑면 (실물 사진): 흰 종이. 봉합 핀이 가로 (y) 로 눕혀 접혀 가운데를 지나고 (도드라진 띠 + 접힌 선), 양 끝은 귀가 접혀 들어가
  //   비스듬한 접힘선 (V) 이 생긴다. 인쇄된 작은 표시 (세 줄 · 삼각형) 가 한쪽 가장자리에. 바닥에 닿는 면이라 0.3 ~ 0.6 mm 만 도드라진다
  const Color bottom_white{0.90, 0.89, 0.86}, crease_line{0.70, 0.69, 0.66}, ink{0.15, 0.15, 0.17};
  const double seam_x = v.uniform(-0.003, 0.003);
  parts.push_back(box(seam_x, 0, 0.0028, W / 2.0 - inset, 0.0, 0.0006, bottom_white, false).with(paper));        // 눕힌 봉합 핀
  parts.push_back(box(seam_x + 0.0028, 0, 0.0002, W / 2.0 - inset, 0.0, 0.0007, crease_line, false).with(paper));  // 핀이 접힌 선
  for (const double end : {-1.0, 1.0}) {  // 귀가 접혀 생긴 비스듬한 선 (양 끝 V)
    for (const double side : {-1.0, 1.0}) {
      const double x0 = seam_x, y0 = end * (W / 2.0 - 0.009), x1 = side * (D / 2.0 - inset - 0.001), y1 = end * (W / 2.0 - inset - 0.001);
      const double cx = (x0 + x1) / 2.0, cy = (y0 + y1) / 2.0, len = std::hypot(x1 - x0, y1 - y0);
      parts.push_back(box(cx, cy, len / 2.0, 0.00025, 0.0, 0.0004, crease_line, false, std::atan2(y1 - y0, x1 - x0)).with(paper));
    }
  }
  for (int i = 0; i < 3; ++i)  // 인쇄 표시: 세 줄
    parts.push_back(box(D / 2.0 - inset - 0.006, -W * 0.25 + 0.0025 * i, 0.0018, 0.0003, 0.0, 0.0003, ink, false));
  parts.push_back(box(D / 2.0 - inset - 0.006, W * 0.3, 0.0012, 0.0012, 0.0, 0.0003, ink, false, 0.785));  // 삼각형 대신 작은 마름모
  // 충돌: 상자 하나
  parts.push_back(hidden(box(0, 0, D / 2.0, W / 2.0, 0.0, H + kTop + kFin, top)));
  return parts;
}

}  // namespace srf_simulator
