#include "srf_simulator/objects/bale/bale.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

Bale::Bale(Material material, double side, double height, unsigned seed) : Solid(make_parts(material, side, height, seed), 400.0) {}

std::vector<SolidPart> Bale::make_parts(Material material, double side, double height, unsigned seed) {
  Variation v(seed);
  const double hx = side / 2.0 * v.uniform(0.96, 1.0), hy = side / 2.0 * v.uniform(0.96, 1.0), hz = height / 2.0, p1 = v.uniform(0.0, 6.28), p2 = v.uniform(0.0, 6.28);
  const std::string picture = material == Material::Cardboard ? "bale_cardboard" : material == Material::Pet ? "bale_pet" : "bale_can";
  const Color tint = v.shade({0.92, 0.92, 0.92}, 0.08), wire{0.3, 0.3, 0.31};
  const double gloss = material == Material::Cardboard ? 0.05 : 0.5;
  const auto bulge = [=](Vec3f p) {  // 철끈 (y = ±0.18 · ±0.55 배) 사이가 불룩하다. 위아래는 눌려 평평하다
    const double u = p[0] / hx, w = p[1] / hy, s = p[2] / hz, between = 0.5 + 0.5 * std::cos(2.0 * kPi * (w - 0.18) / 0.37), out = 0.022 * between * (1.0 - s * s) + 0.008 * std::sin(17.0 * p[2] + p1) * std::cos(13.0 * p[1] + p2);
    return Vec3f{p[0] - 0.026 * u + out * u, p[1] - 0.026 * w + (0.02 * (1.0 - s * s) + 0.006 * std::sin(19.0 * p[2] + p2)) * w, p[2]};
  };
  std::vector<SolidPart> parts;
  Mesh block = *warped(*pad(hx, hy, hz, 0.03, 0.075), bulge);
  smooth_normals(block, 0.7);
  parts.push_back(mesh_part(std::make_shared<const Mesh>(std::move(block)), 0, 0, hz, tint).with({picture, 1.1, gloss}).rough(material == Material::Cardboard ? 0.85 : 0.45));
  Pile bits;  // 삐져나온 조각
  for (int i = 0; i < 60; ++i) {
    const int face = v.pick(4);
    const double a = v.uniform(-0.9, 0.9), z = hz + hz * v.uniform(-0.92, 0.92), x = face < 2 ? (face == 0 ? hx : -hx) * 0.985 : a * hx, y = face < 2 ? a * hy : (face == 2 ? hy : -hy) * 0.985;
    if (material == Material::Cardboard) bits.add(rounded_box(v.uniform(0.02, 0.05), v.uniform(0.03, 0.08), 0.002, 0.001, 1), x, y, z, v.uniform(0.0, 3.1), v.uniform(-0.5, 0.5));
    else bits.add(crumple(*lumpy_sphere(v.uniform(0.025, 0.045), 0.3, seed + static_cast<unsigned>(i), 5), 0.006, static_cast<unsigned>(i), 30.0), x, y, z, v.uniform(0.0, 3.1));
  }
  parts.push_back(bits.part(tint, {picture, 0.7, gloss}).rough(0.6));
  Pile wires;
  for (const double w : {-0.55, -0.18, 0.18, 0.55}) {
    const double y = w * hy, x = hx + 0.004, r = 0.02;
    wires.add(tube({{-x, y, r}, {-x, y, 2.0 * hz - r}, {-x + r, y, 2.0 * hz + 0.001}, {x - r, y, 2.0 * hz + 0.001}, {x, y, 2.0 * hz - r}, {x, y, r}, {x - r, y, 0.002}, {-x + r, y, 0.002}, {-x, y, r}}, 0.002, 6));
    wires.add(tube({{x + 0.002, y - 0.012, hz + 0.03}, {x + 0.012, y + 0.008, hz + 0.01}, {x + 0.003, y + 0.014, hz - 0.04}}, 0.003, 6));  // 꼬아 맨 끝
  }
  parts.push_back(wires.part(wire, {"metal_2", 0.1, 0.5}));
  parts.push_back(hidden(box(0, 0, hx - 0.005, hy - 0.005, 0.0, 2.0 * hz, tint)));
  return parts;
}
}  // namespace srf_simulator
