#include "srf_simulator/objects/pokemon_soda_bottle/pokemon_soda_bottle.hpp"

#include <algorithm>

#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

PokemonSodaBottle::PokemonSodaBottle(bool bare, bool crushed, double fill, unsigned seed)
    : Solid(make_parts(bare, crushed, fill, seed), 0.018 + 0.22 * std::clamp(fill, 0.0, 1.0) * 0.8) {  // 빈 병 18 g + 음료 (몸통 가득 ≈ 176 g)
  graspable = true;
}

std::vector<SolidPart> PokemonSodaBottle::make_parts(bool bare, bool crushed, double fill, unsigned seed) {
  const double r = kDiameter / 2.0;          // 5각형 외접 반지름
  const double neck_r = 0.0105, cap_r = 0.0115;
  const double shoulder_top = 0.150;         // 어깨가 목에 닿는 높이
  const double cap_h = 0.017, ring_h = 0.003;
  const Surface clear{"plastic_1", 0.05, 1.3, 0.26};  // 투명 PET (뒤가 비친다)
  const Color plastic{0.70, 0.80, 0.86};
  std::vector<SolidPart> parts;
  // 바닥: 가운데가 4 mm 들어간 5각 발 → 몸통까지
  parts.push_back(mesh_part(lathe({{0.0, 0.004}, {0.55 * r, 0.0025}, {0.80 * r, 0.0}, {0.90 * r, 0.0}, {r, kBase}}, 5), 0, 0, 0, plastic).with(clear));
  // 몸통: 5각 기둥에 사진 한 바퀴 (알파: 라벨 불투명 · 나머지 투명)
  const double body = kBodyTop - kBase;
  parts.push_back(mesh_part(wrapped_prism(r, r, body, 5, crushed ? 0.32 : 0.0, seed), 0, 0, kBase, {1, 1, 1})
                      .with({bare ? "pokemon_soda_220ml_bare_wrap.png" : "pokemon_soda_220ml_wrap.png", 1.0, 1.0}));
  // 어깨: 5각이 둥글게 좁아져 목으로 (윗면이 비지 않게 목 반지름까지)
  parts.push_back(mesh_part(lathe({{r, kBodyTop}, {0.92 * r, kBodyTop + 0.012}, {0.70 * r, kBodyTop + 0.026}, {neck_r, shoulder_top}}, 5), 0, 0, 0, plastic).with(clear));
  // 목 (둥근) · 흰 고리 · 빨간 스포츠 뚜껑 (원기둥은 위아래가 닫혀 있다)
  const double neck_top = kHeight - cap_h - ring_h;
  parts.push_back(cyl(0, 0, neck_r, shoulder_top - 0.004, neck_top - shoulder_top + 0.006, plastic, false).with(clear));
  parts.push_back(cyl(0, 0, 0.013, neck_top, ring_h, {0.93, 0.93, 0.90}, false).with({"plastic_1", 0.05, 0.4}));
  parts.push_back(cyl(0, 0, cap_r, kHeight - cap_h, cap_h, {0.85, 0.08, 0.06}, false).with({"plastic_1", 0.05, 0.5}));
  // 든 음료 (서 있을 때): 몸통 안쪽 5각 기둥
  if (fill > 0.0) {
    const double level = body * std::clamp(fill, 0.0, 1.0), inner = 0.85 * r;
    parts.push_back(mesh_part(lathe({{0.0, kBase}, {inner, kBase}, {inner, kBase + level}, {0.0, kBase + level}}, 5), 0, 0, 0, {0.55, 0.75, 0.90})
                        .with({"plastic_1", 0.05, 1.0, 0.4}));
  }
  // 충돌: 몸통 원기둥 + 목 · 뚜껑
  parts.push_back(hidden(cyl(0, 0, r * 0.95, 0.0, shoulder_top, plastic)));
  parts.push_back(hidden(cyl(0, 0, cap_r, shoulder_top, kHeight - shoulder_top, plastic)));
  return parts;
}

}  // namespace srf_simulator
