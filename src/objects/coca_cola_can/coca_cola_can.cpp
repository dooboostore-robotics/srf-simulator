#include "srf_simulator/objects/coca_cola_can/coca_cola_can.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>
#include <vector>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

CocaColaCan::CocaColaCan(bool crushed, unsigned seed) : Solid(worn(make_parts(crushed, seed), seed, Wear::item()), 0.013) {  // 빈 캔 13 g
  graspable = true;
}

std::vector<SolidPart> CocaColaCan::make_parts(bool crushed, unsigned seed) {
  Variation v(seed);
  const double r = kDiameter / 2.0, h = crushed ? kCrushedHeight : kHeight;
  // seed: 라벨이 보이는 방향 · 찌그러지지 않은 캔도 작게 눌린 자국 (40 %) · 알루미늄 색 · 따개 방향
  const double turn = v.uniform(0.0, 6.283185307179586);
  const double tab = v.uniform(-3.14159, 3.14159);  // 따개가 향한 쪽
  // 찌그러짐 (실제 캔이 접히는 모양): 캔 벽은 아주 얇아 (지름 / 두께 ≈ 500) 위에서 밟으면 다이아몬드 모양 (Yoshimura) 으로 접힌다 —
  //   둘레에 3 ~ 4 개 마름모 면이 안으로 꺾이고, 접힌 줄 (1 ~ 3 줄) 마다 반 칸씩 엇갈린다. 높이가 133 → 110 mm.
  //   멀쩡한 캔도 떨어뜨리거나 쥐어 생긴 V 자 눌린 자국 (0 ~ 2 개, 1 ~ 3 mm) 이 있다 — 매끈하게 출렁이지 않고 접힌 선이 날카롭다
  struct Dimple {
    double angle, t, half_angle, half_t, depth;
  };
  std::vector<Dimple> dimples;
  for (int i = 0, n = crushed ? 0 : v.pick(3); i < n; ++i)
    dimples.push_back({v.uniform(0.0, 6.2832), v.uniform(0.15, 0.85), v.uniform(0.15, 0.4), v.uniform(0.06, 0.15), v.uniform(0.02, 0.06)});
  const int lobes = 3 + v.pick(2), rows = 1 + v.pick(3);
  const double fold_top = v.chance(0.5) ? v.uniform(0.25, 0.45) : v.uniform(0.55, 0.75), fold_depth = v.uniform(0.25, 0.35), phase = v.uniform(0.0, 6.2832);
  const auto shape = [=](double angle, double t) {
    const auto tri = [](double x) { const double f = x - std::floor(x); return 1.0 - std::abs(2.0 * f - 1.0); };  // 0 ~ 1 톱니 (꼭짓점이 날카롭다)
    double s = 1.0;
    if (crushed) {
      const double row_h = 0.5 / rows;
      for (int k = 0; k < rows; ++k) {
        const double center = fold_top + (k - (rows - 1) / 2.0) * row_h;
        const double band = std::max(0.0, 1.0 - std::abs(t - center) / (row_h * 0.5));
        const double lobe = tri(lobes * (angle + phase) / 6.283185307179586 + 0.5 * k);
        // 마름모 가운데는 안으로 꺾이고 (골), 마름모 사이 모서리는 밖으로 조금 밀려 나온다 (마루) — 접힌 금속은 부피가 그대로라서
        const double fold = band * (lobe - 0.25) / 0.75;
        if (std::abs(fold) > std::abs(1.0 - s)) s = 1.0 - fold_depth * fold;
      }
    }
    for (const auto& d : dimples) {
      const double da = std::abs(std::remainder(angle - d.angle, 6.283185307179586));
      s -= d.depth * std::max(0.0, 1.0 - da / d.half_angle) * std::max(0.0, 1.0 - std::abs(t - d.t) / d.half_t);
    }
    return s;
  };
  const double rim = 0.004;          // 위·아래 알루미늄 테 (사진에서 약 3.7 mm)
  const double body = h - rim - 0.008;  // 아래 테 위 ~ 목 아래 (목 8 mm)
  const Color alu = v.shade({0.55, 0.56, 0.58}, 0.03);  // 무딘 은색 (실기 손목 영상과 맞춘 밝기)
  const Surface metal{"brushed_metal", 0.05, 0.75};
  std::vector<SolidPart> parts;
  // 바닥 (250 ml 슬림 캔 사양, 202 몸통 — canends.com 표): 돔 깊이 9.70 mm, 서는 테 지름 46.36 mm (= 반지름의 0.883).
  //   돔은 구면 (서는 테 안쪽 21 mm 에서 7.5 mm 솟는 반지름 약 33 mm), 서는 테 안쪽 벽은 가파르고 바깥은 몸통까지 비스듬히 오른다.
  //   서는 테 (바닥에 닿는 고리) 는 닳아 조금 어둡다
  {
    constexpr double kDome = 0.0097, kStand = 0.883;
    const double inner = 0.80 * r, sag = kDome - 0.0022, sphere_r = (inner * inner + sag * sag) / (2.0 * sag);
    std::vector<Vec2f> dome;
    for (int i = 0; i <= 12; ++i) {
      const double x = inner * i / 12.0;
      dome.push_back({x, kDome - (sphere_r - std::sqrt(sphere_r * sphere_r - x * x))});
    }
    dome.push_back({0.85 * r, 0.0005});
    parts.push_back(mesh_part(lathe(dome, 48), 0, 0, 0, {alu[0] * 1.25, alu[1] * 1.25, alu[2] * 1.27}).with({"brushed_metal", 0.03, 1.4}));  // 돔: 거울처럼 매끈하게 반짝인다 (실물 사진)
    parts.push_back(mesh_part(lathe({{0.85 * r, 0.0005}, {kStand * r - 0.0005, 0.0}, {kStand * r + 0.0005, 0.0}, {0.91 * r, 0.0006}}, 48), 0, 0, 0,
                              {alu[0] * 0.6, alu[1] * 0.6, alu[2] * 0.6})
                        .with({"brushed_metal", 0.02, 0.4}));  // 서는 테 (닳은 고리)
    parts.push_back(mesh_part(lathe({{0.91 * r, 0.0006}, {0.96 * r, 0.0020}, {0.99 * r, 0.0034}, {r, rim}}, 48), 0, 0, 0, {alu[0] * 1.2, alu[1] * 1.2, alu[2] * 1.22})
                        .with({"brushed_metal", 0.03, 1.3}));  // 바깥 비탈 (넓게 밝은 고리)
  }
  // 몸통: 사진 한 바퀴 (칠한 알루미늄 — 좁고 밝은 반사). 찌그러진 캔은 가운데가 우그러진다
  parts.push_back(mesh_part(wrapped_prism(r, r, body, 40, shape), 0, 0, rim, {1, 1, 1}, turn).with({"coca_cola_250ml_wrap", 1.0, 1.3}));
  // 목 · 뚜껑 (250 ml 슬림 캔 사양 — NOMOQ · Ardagh · Visy 사양서): 목 높이 8 mm, 목 지름 50.0 mm (200 뚜껑), 이음 테 (double seam) 높이 약 2.4 mm.
  //   몸통 → 목으로 둥글게 좁아지고 → 이음 테가 조금 밖으로 말려 올라간다 → 안쪽 벽 (chuck wall) 을 따라 홈 (countersink, 이음 테 위에서 약 6 mm) → 뚜껑 판
  const double top = h, neck = 0.008, seam = 0.0024, plug = 0.025 / 0.02625;  // 목 지름 50 mm = 반지름 비 0.952
  parts.push_back(mesh_part(lathe({{r, top - neck}, {0.995 * r, top - neck + 0.0015}, {0.975 * r, top - neck + 0.0035}, {plug * r, top - seam - 0.0006},
                                   {plug * r, top - seam}, {0.972 * r, top - seam + 0.0004}, {0.975 * r, top - 0.0008}, {0.965 * r, top}, {0.93 * r, top},
                                   {0.915 * r, top - 0.0012}, {0.895 * r, top - 0.0055}, {0.885 * r, top - 0.0062}, {0.87 * r, top - 0.0058}},
                                  48),
                            0, 0, 0, alu)
                      .with(metal));
  // 뚜껑 (실물 코카-콜라 캔 뚜껑 사진 기준 — 반짝이는 은색 판):
  //   가운데 리벳 · 그 위를 덮은 따개 (길쭉한 둥근 판에 손가락 구멍 하나와 리벳 둘레 구멍, 길이 약 22 mm · 폭 12 mm),
  //   따개 코 쪽의 물방울 (콩팥) 모양 따는 금과 그 둘레로 휘어 도드라진 비드 두 줄, 가장자리 쪽 점자 (볼록한 점 여섯).
  //   모두 모양 (메시) 이다 — 깊이 카메라 · 그리퍼도 같은 굴곡을 본다
  const double lid = top - 0.0058, ux = std::cos(tab), uy = std::sin(tab);
  const auto along = [&](double u, double w, double z) { return Vec3f{ux * u - uy * w, uy * u + ux * w, z}; };
  const Color lid_alu{alu[0] * 1.05, alu[1] * 1.05, alu[2] * 1.07};
  const Surface shiny{"brushed_metal", 0.03, 1.1};
  parts.push_back(mesh_part(lathe({{0.87 * r, lid}, {0.0, lid}}, 64), 0, 0, 0, lid_alu).with(shiny));  // 판
  const auto groove = [&](std::vector<Vec3f> path, double half_w, double half_h, Color c, bool closed) {
    if (closed) path.push_back(path.front());
    parts.push_back(mesh_part(sweep(path, rounded_rect_section(half_w, half_h, std::min(half_w, half_h) * 0.9, 2), {0, 0, 1}, !closed), 0, 0, 0, c).with(shiny));
  };
  {  // 따는 금: 코 앞 둥근 금 → 리벳 양옆으로 좁아지며 돌아온다 (가는 어두운 홈)
    std::vector<Vec3f> score;
    for (int i = 0; i <= 32; ++i) {
      const double a2 = -2.0 + 4.0 * i / 32.0;
      score.push_back(along(0.0075 + 0.0072 * std::cos(a2), 0.0068 * std::sin(a2), lid + 0.00008));
    }
    groove(score, 0.00018, 0.00006, {alu[0] * 0.5, alu[1] * 0.5, alu[2] * 0.52}, false);
    for (const double rad : {0.0098, 0.0118}) {  // 둘레 비드 (도드라진 휜 줄 두 개)
      std::vector<Vec3f> bead;
      for (int i = 0; i <= 28; ++i) {
        const double a2 = -1.25 + 2.5 * i / 28.0;
        bead.push_back(along(0.0060 + rad * std::cos(a2), rad * 0.95 * std::sin(a2), lid + 0.0002));
      }
      groove(bead, 0.0005, 0.0002, lid_alu, false);
    }
  }
  parts.push_back(sphere(0.0, 0.0, 0.0017, lid + 0.0006, lid_alu, false).with(shiny));  // 리벳
  {  // 따개: 바깥 둘레 (둥근 판) · 손가락 구멍과 리벳 구멍 사이 다리 · 리벳 둘레 고리 · 코 판 — 뚜껑에서 0.5 ~ 0.9 mm 떠 있다
    const double tz = lid + 0.0008, left = -0.0165, right = 0.0060, half = 0.0062;
    std::vector<Vec3f> outline;
    for (int i = 0; i <= 24; ++i) outline.push_back(along(right - half + half * std::cos(-1.5708 + 3.1416 * i / 24.0), half * std::sin(-1.5708 + 3.1416 * i / 24.0), tz));
    for (int i = 0; i <= 24; ++i) outline.push_back(along(left + half + half * std::cos(1.5708 + 3.1416 * i / 24.0), half * std::sin(1.5708 + 3.1416 * i / 24.0), tz + 0.0003));
    groove(outline, 0.0009, 0.00022, lid_alu, true);
    parts.push_back(mesh_part(rounded_box(0.0009, half - 0.0006, 0.00022, 0.0001, 2), along(-0.0062, 0, 0)[0], along(-0.0062, 0, 0)[1], tz + 0.0001, lid_alu, tab).with(shiny));  // 다리
    std::vector<Vec3f> ring;
    for (int i = 0; i <= 32; ++i) ring.push_back(along(0.0032 * std::cos(6.2832 * i / 32.0), 0.0032 * std::sin(6.2832 * i / 32.0), tz));
    groove(ring, 0.0008, 0.0002, lid_alu, true);
    parts.push_back(mesh_part(rounded_box(0.0012, half - 0.0008, 0.00022, 0.0001, 2), along(0.0042, 0, 0)[0], along(0.0042, 0, 0)[1], tz - 0.0001, lid_alu, tab).with(shiny));  // 코 판
  }
  for (int i = 0; i < 6; ++i) {  // 점자 (볼록한 점, 2 × 3)
    const double a2 = tab + 1.0 + 0.09 * (i / 2), rad = 0.0195 - 0.0016 * (i % 2);
    parts.push_back(sphere(rad * std::cos(a2), rad * std::sin(a2), 0.00045, lid + 0.0001, lid_alu, false).with(shiny));
  }
  // 충돌: 원기둥 하나 (그리퍼 · 바닥과)
  parts.push_back(hidden(cyl(0, 0, r, 0.0, h, alu)));
  return parts;
}

}  // namespace srf_simulator
