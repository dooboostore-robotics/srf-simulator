#include "srf_simulator/objects/emong_carton/emong_carton.hpp"

#include <random>

namespace srf_simulator {

EmongCarton::EmongCarton(Flavor flavor, bool crushed, unsigned seed) : Solid(make_parts(flavor, crushed, seed), 0.010) {  // 빈 팩 10 g
  graspable = true;
}

EmongCarton::Shape EmongCarton::shape(bool crushed, unsigned seed) {
  if (!crushed) return {};
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  Shape s;
  s.depth = kDepth * (0.5 + 0.2 * u(rng));      // 37 mm → 50 ~ 70 %
  s.body = kBodyHeight * (0.85 + 0.1 * u(rng));  // 85 ~ 95 %
  s.bend = (u(rng) - 0.5) * 0.3;                 // ±8.6°
  return s;
}

std::vector<SolidPart> EmongCarton::make_parts(Flavor flavor, bool crushed, unsigned seed) {
  const bool matcha = flavor == Flavor::Matcha;
  const std::string name = matcha ? "matcha_emong_190ml" : "choco_emong_190ml";
  const auto [D, H, bend] = shape(crushed, seed);
  const double W = kWidth, e = 0.0004;  // 그림 판은 몸통 상자 겉에서 0.4 mm 밖
  const Color top = matcha ? Color{0.33, 0.45, 0.22} : Color{0.42, 0.19, 0.14};
  const Surface paper{"paper", 0.1, 0.25};
  std::vector<SolidPart> parts;
  // 몸통 상자 (윗면 · 밑면 · 옆 모서리가 닫힌다): 밑면은 접어 붙인 흰 종이
  parts.push_back(box(0, 0, D / 2.0, W / 2.0, 0.0, H, {0.92, 0.91, 0.88}, false).with(paper));
  // 네 옆면 그림 (밖에서 본 모습 — 그림 위 = 위)
  const auto face = [&](const std::string& image, double w, double x, double y, double yaw) {
    return mesh_part(image_quad(w, H), x, y, H / 2.0, {1, 1, 1}, yaw).with({image, 1.0, 0.25});
  };
  parts.push_back(face(name + "_front", W, D / 2.0 + e, 0.0, bend));
  parts.push_back(face(name + "_front", W, -D / 2.0 - e, 0.0, 3.14159265358979323846 - bend));
  parts.push_back(face(name + "_side", D, 0.0, W / 2.0 + e, 1.5707963267948966));
  parts.push_back(face(name + "_side", D, 0.0, -W / 2.0 - e, -1.5707963267948966));
  // 윗면 (맛 색) · 지붕 접합 핀
  parts.push_back(box(0, 0, D / 2.0 + e, W / 2.0 + e, H, kTop, top, false).with(paper));
  parts.push_back(box(0, 0, 0.002, W * 0.46, H + kTop, kFin, top, false).with(paper));
  // 충돌: 상자 하나
  parts.push_back(hidden(box(0, 0, D / 2.0, W / 2.0, 0.0, H + kTop + kFin, top)));
  return parts;
}

}  // namespace srf_simulator
