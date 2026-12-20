#include "srf_simulator/objects/coca_cola_can/coca_cola_can.hpp"

#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

CocaColaCan::CocaColaCan(bool crushed, unsigned seed) : Solid(make_parts(crushed, seed), 0.013) {  // 빈 캔 13 g
  graspable = true;
}

std::vector<SolidPart> CocaColaCan::make_parts(bool crushed, unsigned seed) {
  const double r = kDiameter / 2.0, h = crushed ? kCrushedHeight : kHeight;
  const double rim = 0.004;          // 위·아래 알루미늄 테 (사진에서 약 3.7 mm)
  const double body = h - 2.0 * rim;
  const Color alu{0.55, 0.56, 0.58};  // 무딘 은색 (실기 손목 영상과 맞춘 밝기)
  const Surface metal{"brushed_metal", 0.05, 1.0};
  std::vector<SolidPart> parts;
  // 바닥: 가운데가 5 mm 들어간 돔 → 서는 테 (지름의 85 %) → 바깥 테가 몸통까지 오른다
  parts.push_back(mesh_part(lathe({{0.0, 0.005}, {0.45 * r, 0.0042}, {0.75 * r, 0.0018}, {0.84 * r, 0.0}, {0.90 * r, 0.0}, {0.97 * r, 0.0015}, {r, rim}}, 40), 0, 0, 0, alu)
                      .with(metal));
  // 몸통: 사진 한 바퀴 (칠한 알루미늄 — 좁고 밝은 반사). 찌그러진 캔은 가운데가 우그러진다
  parts.push_back(mesh_part(wrapped_prism(r, r, body, 40, crushed ? 0.28 : 0.0, seed), 0, 0, rim, {1, 1, 1}).with({"coca_cola_250ml_wrap", 1.0, 1.3}));
  // 어깨 → 입술 테 → 안쪽으로 접혀 들어간 홈 → 뚜껑 판 (가운데까지 닫는다)
  const double top = h;
  parts.push_back(mesh_part(lathe({{r, top - rim}, {0.93 * r, top - 0.0022}, {0.87 * r, top - 0.0004}, {0.86 * r, top}, {0.83 * r, top}, {0.82 * r, top - 0.0030}}, 40), 0, 0, 0, alu)
                      .with(metal));
  parts.push_back(mesh_part(lathe({{0.82 * r, top - 0.0030}, {0.78 * r, top - 0.0024}, {0.0, top - 0.0024}}, 40), 0, 0, 0, {0.36, 0.37, 0.39}).with({"brushed_metal", 0.05, 0.8}));
  // 따개 (리벳 둘레로 눕힌 고리)
  parts.push_back(box(0.006, 0.0, 0.007, 0.004, top - 0.0024, 0.0012, {0.70, 0.70, 0.72}, false).with(metal));
  // 충돌: 원기둥 하나 (그리퍼 · 바닥과)
  parts.push_back(hidden(cyl(0, 0, r, 0.0, h, alu)));
  return parts;
}

}  // namespace srf_simulator
