#include "srf_simulator/objects/cardboard_box/cardboard_box.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

namespace {

// 덮개 한 장의 모양: 가운데가 원점인 판을 φ 만큼 편다 (φ = 0 닫힘 · π/2 곧게). 긴 쪽 (지역 +y) 이 덮개 방향 — 두 쪽에 놓을 때 자리는 호출하는 쪽이 정한다
std::shared_ptr<const Mesh> flap_mesh(double half_w, double len, double phi, int sign) {
  const double alpha = std::atan2(std::sin(phi), -sign * std::cos(phi));  // 판의 긴 쪽 (지역 +y) 을 덮개 방향으로
  const double ca = std::cos(alpha), sa = std::sin(alpha);
  auto src = rounded_box(half_w, len / 2.0, 0.0006, 0.0003, 2);
  auto out = std::make_shared<Mesh>(*src);
  for (auto& p : out->positions) {  // x 축 둘레로 돌린다
    const double y = p[1], z = p[2];
    p[1] = static_cast<float>(y * ca - z * sa), p[2] = static_cast<float>(y * sa + z * ca);
  }
  for (auto& n : out->normals) {
    const double y = n[1], z = n[2];
    n[1] = static_cast<float>(y * ca - z * sa), n[2] = static_cast<float>(y * sa + z * ca);
  }
  return out;
}

}  // namespace

CardboardBox::CardboardBox(unsigned seed, bool crushed, double width, double thickness, double box_height)
    : Solid(worn(make_parts(seed, crushed, width, thickness, box_height), seed, Wear::cardboard()), 0.15) {
  graspable = false;
}

std::vector<SolidPart> CardboardBox::make_parts(unsigned seed, bool crushed, double width, double thickness, double box_height) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  const double w = width / 2.0, t = thickness / 2.0, h = box_height, e = 0.0004;
  const Color tint = v.shade({1.0, 1.0, 1.0}, 0.04);  // 골판지 색 (바래거나 짙다)
  // 윗덮개 상태 (실제 상자 — 테이프로 닫힌 것 · 한쪽만 열린 것 · 양쪽 다 열린 것): 0 닫힘 · 1 긴 덮개 한 장 열림 · 2 긴 덮개 두 장 열림.
  //   열린 덮개는 윗모서리를 축으로 세워져 있고, 그때는 윗면 덮개 판을 빼 몸 윗면 (바닥 덮개와 같은 골판지) 이 드러난다
  const int flap_state = v.pick(3);
  std::vector<SolidPart> parts{
      box(0, 0, w - (crushed ? 0.02 : 0.007), t - (crushed ? 0.02 : 0.007), 0.003, h - 0.006, {0.45 * tint[0], 0.4 * tint[1], 0.33 * tint[2]}, false).with({"cardboard_plain", 0.12, 0.05}),  // 몸 — 안으로 (면이 눌려 들어가도 속이 비치지 않게), 위아래는 덮개 안쪽 (같은 높이 면이 겹쳐 깜빡이지 않게)
      box(0, 0, w + e, t + e, 0.0, 0.002, tint, false).with({"cardboard_plain", 0.12, 0.05}),                  // 밑면 덮개 (무늬 없는 골판지, 옆 판 끝까지)
      hidden(box(0, 0, w, t, 0.0, h, tint)),  // 충돌: 상자 크기 그대로 하나
  };
  if (flap_state == 0) parts.push_back(box(0, 0, w + e, t + e, h - 0.002, 0.002, tint, false).with({"cardboard_plain", 0.12, 0.05}));  // 윗면 덮개 (닫힌 상자)
  else {
    // 열린 덮개: 긴 쪽 (±y) 윗모서리에서 세운다. 한 장이면 아무 쪽 하나 (seed), 두 장이면 둘 다
    const double open = v.uniform(1.7, 2.1);  // 덮개가 선 각 (rad, π/2 = 곧게)
    const int first = v.chance(0.5) ? 1 : -1;
    for (int sign : {first, -first})
      if (sign == first || flap_state == 2) {
        // 윗모서리 (y = sign · t, z = h) 가 축 · 판 길이 t: 가운데 = 모서리 + 덮개 방향 · t / 2
        const double cy = sign * t - sign * std::cos(open) * t / 2.0, cz = h + std::sin(open) * t / 2.0;
        parts.push_back(mesh_part(flap_mesh(width / 2.0, t, open, sign), 0, cy, cz, tint).with({"cardboard_plain", 0.12, 0.05}));
      }
  }
  // 눌린 자국 (실제 골판지가 눌리는 모양): 부딪힌 자리가 곧은 접힘선으로 꺾여 들어간다 — 윗모서리가 눌려 가로로 접힌 줄,
  //   면 가운데 점으로 눌린 자국 (각뿔), 모서리 근처 짧은 비스듬한 접힘. 상자마다 0 ~ 3 개, 2 ~ 6 mm. 판 가장자리는 붙어 있다 (pin)
  // 찌그러진 상자: 눌린 윗모서리 (+y · −y 중 한 쪽, 위) 에서 반대쪽 아래로 내려가는 대각선 접힘이 모든 옆 판에 이어진다
  const double corner_side = v.chance(0.5) ? 1.0 : -1.0, crush_depth = v.uniform(0.01, 0.02), crush_end = v.uniform(-0.2, 0.2) * h;
  const auto dents = [&](double fw) {
    std::vector<Crease> c;
    if (crushed) {
      c.push_back({{0, corner_side * fw / 2, h / 2 - v.uniform(0.0, 0.03)}, {0, -corner_side * fw * 0.2, crush_end}, crush_depth, std::min(fw, h) * 0.45});
      c.push_back({{0, corner_side * fw / 2, h / 2 - 0.01}, {0, corner_side * fw * 0.1, h / 2 - 0.01}, crush_depth * 0.6, 0.02});  // 눌린 모서리의 가로 접힘
    }
    for (int i = 0, n = v.pick(4); i < n; ++i) {
      switch (v.pick(3)) {
        case 0: {  // 윗모서리 눌림: 위에서 2 ~ 4 cm 아래 가로선
          const double z = h / 2 - v.uniform(0.02, 0.04), y0 = v.uniform(-fw / 2, 0), y1 = y0 + v.uniform(0.04, fw / 2);
          c.push_back({{0, y0, z}, {0, y1, z + v.uniform(-0.01, 0.01)}, v.uniform(0.002, 0.004), v.uniform(0.012, 0.02)});
          break;
        }
        case 1: {  // 점으로 눌린 자국
          const double y = v.uniform(-fw / 2 + 0.03, fw / 2 - 0.03), z = v.uniform(-h / 2 + 0.03, h / 2 - 0.03);
          c.push_back({{0, y, z}, {0, y, z}, v.uniform(0.002, 0.006), v.uniform(0.02, 0.05)});
          break;
        }
        default: {  // 모서리 근처 비스듬한 접힘
          const double y = (v.chance(0.5) ? 1 : -1) * (fw / 2 - v.uniform(0.01, 0.03)), z = v.uniform(-h / 2, h / 2);
          c.push_back({{0, y, z}, {0, y - std::copysign(v.uniform(0.02, 0.05), y), z + v.uniform(-0.04, 0.04)}, v.uniform(0.002, 0.004), v.uniform(0.01, 0.02)});
        }
      }
    }
    return c;
  };
  const auto face = [&](const char* image, double fw, double x, double y, double yaw) {
    return mesh_part(creased(*image_grid(fw, h, 24, 24), dents(fw), crushed ? 0.002 : 0.008), x, y, h / 2.0, tint, yaw).with({image, 1.0, 0.05});
  };
  parts.push_back(face("cardboard_big", width, 0.0, t + e, kPi / 2.0));
  parts.push_back(face("cardboard_big", width, 0.0, -t - e, -kPi / 2.0));
  parts.push_back(face("cardboard_side", thickness, w + e, 0.0, 0.0));
  parts.push_back(face("cardboard_side", thickness, -w - e, 0.0, kPi));
  // 테이프: 위를 x 로 가로질러 양 끝이 좁은 면으로 조금 내려온다
  if (v.chance(0.8)) {
    const double tape = v.uniform(0.045, 0.05), down = v.uniform(0.03, 0.07), y = v.uniform(-0.004, 0.004);
    const Color brown = v.shade({0.48, 0.37, 0.24}, 0.05);  // 갈색 포장 테이프 (반투명한 황갈색)
    const Surface glossy{"plastic_1", 0.05, 0.3};
    parts.push_back(box(0, y, w + 0.0006, std::min(t, tape / 2.0), h, 0.0004, brown, false).with(glossy));
    parts.push_back(box(w + 0.0008, y, 0.0003, std::min(t, tape / 2.0), h - down, down, brown, false).with(glossy));
    parts.push_back(box(-w - 0.0008, y, 0.0003, std::min(t, tape / 2.0), h - down, down, brown, false).with(glossy));
  }
  // 눌린 모서리 (윗모서리를 따라 어두운 짧은 줄)
  for (int i = 0, n = v.pick(3); i < n; ++i) {
    const double side = v.chance(0.5) ? 1.0 : -1.0;
    parts.push_back(box(v.uniform(-w * 0.8, w * 0.8), side * (t + 2 * e), v.uniform(0.01, 0.03), 0.0003, h - v.uniform(0.005, 0.03), v.uniform(0.002, 0.006),
                        {0.35, 0.26, 0.17}, false).rough(roughness::kPaper));
  }
  return parts;
}

}  // namespace srf_simulator
