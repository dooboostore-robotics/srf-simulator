#include "srf_simulator/objects/olive_tree/olive_tree.hpp"

#include "srf_simulator/objects/solid/pot_plant.hpp"
#include <algorithm>
#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


OliveTree::OliveTree(unsigned seed) : Solid(worn(make_parts(seed), seed, Wear::soft()), 60.0) {}

std::vector<SolidPart> OliveTree::make_parts(unsigned seed) {
  constexpr double kPi = 3.14159265358979323846;
  Variation v(seed);
  double soil = 0.0;
  std::vector<SolidPart> parts = make_pot(v, 0.28, 0.45, soil);  // 무거운 화분 (나무가 쓰러지지 않게 아래에 무게) — 모양 · 재질은 seed 마다
  const Color bark = v.shade({0.5, 0.42, 0.34}, 0.1), leaf = v.shade({0.62, 0.78, 0.5}, 0.1);
  const double lean = v.uniform(-0.25, 0.25), tall = v.uniform(0.85, 1.15);  // 기운 정도 · 키 (줄기 높이 배율)
  const double top = soil + 1.4 * tall;  // 줄기 끝 높이
  // 줄기: 한 그루 (큰 것) 또는 두 갈래 (밑동에서 둘로 갈라진 것)
  const bool twin = v.chance(0.4);
  const int trunks = twin ? 2 : 1;
  for (int t = 0; t < trunks; ++t) {
    const double ox = twin ? (t == 0 ? -0.05 : 0.05) : 0.0;
    const double lx = twin ? lean * 0.6 + (t == 0 ? -0.08 : 0.08) : lean * 1.2;
    const auto path = srf_simulator::bezier({ox, 0, soil}, {ox + 0.05, 0, soil + 0.5 * tall}, {lx, 0.05, top - 0.4 * tall}, {lx * 1.1, 0.0, top}, 20);
    for (const std::size_t k : {0U, 10U}) parts.push_back(hidden_rod(path[k], path[k + 10], twin ? 0.035 : 0.045, bark));  // 줄기 (충돌). 가지 · 잎은 부딪히지 않는다
    parts.push_back(mesh_part(warped(*srf_simulator::sweep(path, srf_simulator::circle_section(twin ? 0.035 : 0.045, 12), {1, 0, 0}), [&](Vec3f p) {  // 밑동이 굵고 위로 가늘다, 껍질이 울퉁불퉁
                                const double at = std::clamp((p[2] - soil) / (top - soil), 0.0, 1.0);
                                const Vec3f& axis = path[static_cast<std::size_t>(std::lround(at * static_cast<double>(path.size() - 1)))];
                                const double k = 1.3 - 0.75 * at + 0.45 * std::exp(-14.0 * at) + 0.09 * std::sin(41.0 * p[2] + 3.0 * std::atan2(p[1] - axis[1], p[0] - axis[0]));
                                return Vec3f{axis[0] + (p[0] - axis[0]) * k, axis[1] + (p[1] - axis[1]) * k, p[2]};
                              }),
                              0, 0, 0, bark)
                        .with({"wood", 0.3, 0.1}));
  }
  // 잎 덩어리: 가지 끝마다 한 뭉치. 넓게 (퍼진 · 둥근) 또는 높게 (세운) 퍼진다
  const bool wide = v.chance(0.5);
  for (int i = 0, n = 5 + v.pick(4); i < n; ++i) {
    const double a = v.uniform(0.0, 2.0 * kPi), r = v.uniform(0.15, 0.45) * (wide ? 1.2 : 0.8), z = v.uniform(1.25, 2.1) * tall, size = v.uniform(0.2, 0.32);
    const double cx = lean + r * std::cos(a) * 0.7, cy = r * std::sin(a) * 0.7, cz = soil + z * (wide ? 0.9 : 1.05);
    parts.push_back(mesh_part(srf_simulator::sweep({{lean * 1.1, 0, top - 0.1 * tall}, {0.4 * lean * 1.1 + 0.6 * cx, 0.6 * cy, 0.5 * (top - 0.1 * tall) + 0.5 * (cz - size * 0.5) - 0.03}, {cx, cy, cz - size * 0.5}}, srf_simulator::circle_section(0.012, 7), {1, 0, 0}),
                              0, 0, 0, bark)
                        .with({"wood", 0.3, 0.1}));
    parts.push_back(mesh_part(fittings::bush(seed * 19U + static_cast<unsigned>(i), size, 62, 0.13, 0.03), cx, cy, cz, v.shade(leaf, 0.1), a)
                        .with({"leaves", 0.35, 0.05}));
  }
  return parts;
}

}  // namespace srf_simulator
