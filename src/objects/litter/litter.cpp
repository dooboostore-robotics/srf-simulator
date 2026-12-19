#include "srf_simulator/objects/litter/litter.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {


Litter::Litter(double spread, unsigned seed) : Solid(make_parts(spread, seed), 0) {
  contact_shadow_ = ContactShadow::None;
}

std::vector<SolidPart> Litter::make_parts(double spread, unsigned seed) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kFloor = 0.003;  // 마루 윗면
  Variation v(seed);
  std::vector<SolidPart> parts;
  const int count = 2 + v.pick(6);
  for (int i = 0; i < count; ++i) {
    const double r = spread * std::sqrt(v.uniform(0.0, 1.0)), a = v.uniform(0.0, 2.0 * kPi);
    const double x = r * std::cos(a), y = r * std::sin(a), yaw = v.uniform(0.0, 2.0 * kPi);
    const unsigned piece = seed * 31U + static_cast<unsigned>(i);
    switch (v.pick(5)) {
      case 0: {  // 구겨진 종이 뭉치
        const double size = v.uniform(0.025, 0.045);
        parts.push_back(mesh_part(srf_simulator::lumpy_sphere(size, 0.35, piece, 8), x, y, kFloor + size * 0.8, v.shade({0.96, 0.96, 0.93}, 0.05), yaw)
                            .with({"paper", 0.08, 0.05}));
        break;
      }
      case 1: {  // 찌그러진 캔 (누워 있다)
        const auto can = srf_simulator::crumple(*srf_simulator::lathe({{0.0, -0.06}, {0.033, -0.06}, {0.033, 0.055}, {0.027, 0.062}, {0.0, 0.062}}, 20), 0.006, piece);
        SolidPart part = mesh_part(can, x, y, kFloor + 0.031, v.chance(0.5) ? Color{0.75, 0.1, 0.1} : Color{0.15, 0.35, 0.7}, yaw);
        part.pitch = kPi / 2.0;
        parts.push_back(part.with({"brushed_metal", 0.1, 0.8}));
        break;
      }
      case 2:  // 병뚜껑
        parts.push_back(mesh_part(srf_simulator::lathe({{0.0, 0.0}, {0.015, 0.0}, {0.015, 0.008}, {0.0, 0.008}}, 16), x, y, kFloor, v.shade({0.9, 0.9, 0.92}, 0.4))
                            .with({"metal_3", 0.05, 0.6}));
        break;
      case 3: {  // 구겨진 포장지
        const auto wrapper = srf_simulator::crumple(*srf_simulator::rounded_box(0.06, 0.04, 0.002, 0.001, 2), 0.008, piece);
        parts.push_back(mesh_part(wrapper, x, y, kFloor + 0.008, v.shade({0.85, 0.7, 0.15}, 0.5), yaw).with({"metal_2", 0.08, 0.7}));
        break;
      }
      default: {  // 쓰러진 종이컵
        SolidPart part = mesh_part(srf_simulator::lathe({{0.0, -0.045}, {0.025, -0.045}, {0.035, 0.045}, {0.033, 0.045}, {0.023, -0.04}, {0.0, -0.04}}, 20), x, y,
                                   kFloor + 0.032, {0.95, 0.94, 0.9}, yaw);
        part.pitch = kPi / 2.0 - 0.15;
        parts.push_back(part.with({"paper", 0.1, 0.1}));
        break;
      }
    }
  }
  return parts;
}

}  // namespace srf_simulator
