#include "srf_simulator/objects/white_column/white_column.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

WhiteColumn::WhiteColumn(double level, unsigned seed) : Solid(worn(make_parts(level, seed), seed, Wear::architecture()), 0.0) {}

std::vector<SolidPart> WhiteColumn::make_parts(double level, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846, kRadius = 0.13;
  Variation v(seed);
  const Color paint = v.shade({0.96, 0.96, 0.95}, 0.03);
  std::vector<SolidPart> parts{cyl(0, 0, kRadius, 0.0, level, paint).with({"plaster_wall", 0.8, 0.12}),
                               // 걸레받이: 바닥에 닿는 아래는 살짝 들어가고 (그림자 홈), 위 모서리는 둥글게 기둥 면으로 이어진다
                               mesh_part(srf_simulator::lathe({{kRadius + 0.004, 0.0}, {kRadius + 0.009, 0.004}, {kRadius + 0.01, 0.06}, {kRadius + 0.009, 0.072},
                                                               {kRadius + 0.006, 0.079}, {kRadius + 0.002, 0.083}, {kRadius - 0.001, 0.085}},
                                                              48),
                                         0, 0, 0, v.shade({0.82, 0.83, 0.85}, 0.03))
                                   .with({v.material("metal", {2, 3}), 0.2, 0.55})};
  // 벗겨진 칠 · 긁힘 (아래쪽, 카트 · 의자에 부딪힌 자리): 기둥 겉에 붙은 얇은 조각
  for (int i = 0, n = v.pick(4); i < n; ++i) {
    const double a = v.uniform(0.0, 2.0 * kPi), z = v.uniform(0.1, 0.9), w = v.uniform(0.01, 0.05);
    parts.push_back(mesh_part(srf_simulator::crumple(*srf_simulator::rounded_box(0.0008, w, v.uniform(0.005, 0.03), 0.0005, 1), 0.0015, seed * 3U + static_cast<unsigned>(i)),
                              (kRadius + 0.0005) * std::cos(a), (kRadius + 0.0005) * std::sin(a), z, {1.0, 1.0, 1.0}, a)
                        .with({v.material("plaster", {2, 3}), 0.3, 0.05}));
  }
  return parts;
}

}  // namespace srf_simulator
