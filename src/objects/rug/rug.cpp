#include "srf_simulator/objects/rug/rug.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/wavy_floor/wavy_floor.hpp"

namespace srf_simulator {

Rug::Rug(double length, double width, double center_x, double center_y, unsigned seed, bool wavy) : Solid(make_parts(length, width, center_x, center_y, seed, wavy), 0.0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> Rug::make_parts(double length, double width, double center_x, double center_y, unsigned seed, bool wavy) {
  constexpr int kCells = 16;  // 가로 · 세로 격자 (물결을 따라간다)
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  const bool round = v.chance(0.35);  // 둥근 러그 (타원 · 원) · 네모 러그
  const bool fringe = !round && v.chance(0.4);  // 짧은 쪽 끝의 술
  const bool border = !round && v.chance(0.5);  // 가장자리 띠 (다른 색)
  auto mesh = std::make_shared<Mesh>();
  // 그림 한 장 = 러그 전체 (uv 0..1). 높이는 물결 + 4 mm
  const auto point = [&](int i, int j) {
    const double u = static_cast<double>(i) / kCells, w = static_cast<double>(j) / kCells;
    double x = (u - 0.5) * length, y = (w - 0.5) * width;
    if (round) {  // 가운데에서 바깥으로 (u = 한 바퀴, w = 가운데 0 ~ 가장자리 1)
      const double angle = 2.0 * kPi * u;
      x = w * 0.5 * length * std::cos(angle);
      y = w * 0.5 * width * std::sin(angle);
    }
    const double h = (wavy ? WavyFloor::ripple(center_x + x, center_y + y) : 0.0) + 0.004;
    mesh->positions.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(h)});
    mesh->normals.push_back({0.0F, 0.0F, 1.0F});
    // 그림은 위에서 내려다본 평면 그대로 입힌다 (정사영): 둥근 러그도 그림의 동심원이 찌그러지지 않는다
    mesh->uvs.push_back({static_cast<float>(x / length + 0.5), static_cast<float>(0.5 - y / width)});
    return static_cast<std::uint32_t>(mesh->positions.size() - 1);
  };
  for (int j = 0; j < kCells; ++j) {
    for (int i = 0; i < kCells; ++i) {
      const auto a = point(i, j), b = point(i + 1, j), c = point(i + 1, j + 1), d = point(i, j + 1);
      mesh->indices.insert(mesh->indices.end(), {a, b, c, a, c, d});
    }
  }
  // 색 조: 원래 그림 (흰 바탕) 에 옅은 색을 곱한다 (크림 · 회색 · 연한 파랑 · 연한 붉은 빛)
  const Color tints[] = {{1.0, 1.0, 1.0}, {0.95, 0.9, 0.8}, {0.8, 0.84, 0.9}, {0.92, 0.8, 0.8}};
  const Color tint = v.shade(tints[v.pick(4)], 0.03);
  std::vector<SolidPart> parts{mesh_part(mesh, 0, 0, 0, tint).with({"rug.png", 1.0, 0.0})};
  const Color trim = v.shade({0.35, 0.3, 0.45}, 0.15);  // 가장자리 띠 · 술의 색 (짙은 색)
  if (border) {  // 가장자리 띠: 네 줄을 얇은 상자로 (그림 위에 살짝 떠 있다)
    const double t = 0.035, hz = 0.0015;
    parts.push_back(box(0, width / 2.0 - t / 2.0, length / 2.0, t / 2.0, 0.004, hz, trim, false).rough(roughness::kFabric));
    parts.push_back(box(0, -(width / 2.0 - t / 2.0), length / 2.0, t / 2.0, 0.004, hz, trim, false).rough(roughness::kFabric));
    parts.push_back(box(length / 2.0 - t / 2.0, 0, t / 2.0, width / 2.0, 0.004, hz, trim, false).rough(roughness::kFabric));
    parts.push_back(box(-(length / 2.0 - t / 2.0), 0, t / 2.0, width / 2.0, 0.004, hz, trim, false).rough(roughness::kFabric));
  }
  if (fringe) {  // 짧은 쪽 끝의 술 (가는 실 여러 가닥)
    for (int i = 0; i < 14; ++i) {
      const double y = -width * 0.42 + width * 0.84 * i / 13.0;
      for (const double sign : {-1.0, 1.0}) {
        parts.push_back(box(sign * (length / 2.0 - 0.012), y, 0.012, 0.0015, 0.004, 0.002, trim, false).rough(roughness::kFabric));  // 가장자리 안쪽 (발자국 밖으로 나가지 않게)
      }
    }
  }
  return parts;
}

}  // namespace srf_simulator
