#include "srf_simulator/objects/mesh_cage/mesh_cage.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

MeshCage::MeshCage(double length, double width, double height, unsigned seed) : Solid(make_parts(length, width, height, seed), 45.0) {}

std::vector<SolidPart> MeshCage::make_parts(double length, double width, double height, unsigned seed) {
  Variation v(seed);
  const Color zinc = v.shade(v.chance(0.6) ? Color{0.6, 0.61, 0.62} : v.chance(0.5) ? Color{0.08, 0.18, 0.4} : Color{0.6, 0.4, 0.05}, 0.06), dark{0.06, 0.06, 0.065};
  const double hx = length / 2.0, hy = width / 2.0, wheel = 0.062, low = 0.17;
  std::vector<SolidPart> parts;
  Pile frame, black;
  for (int k = 0; k < 4; ++k) {
    const double x = (k % 3 == 0 ? 1.0 : -1.0) * hx, y = (k < 2 ? 1.0 : -1.0) * hy;
    frame.add(tube({{x, y, low}, {x, y, height}}, 0.0135, 12));
    black.add(tyre(wheel, 0.018, 0.035, 18), x * 0.86, y * 0.86, wheel, v.uniform(0.0, 3.0)), frame.add(tube({{x * 0.86, y * 0.86 - 0.024, wheel}, {x * 0.86, y * 0.86 + 0.024, wheel}}, 0.03, 12));
    frame.add(rounded_box(0.03, 0.03, 0.02, 0.004, 1), x * 0.86, y * 0.86, low - 0.03);
    parts.push_back(hidden(sphere(x * 0.86, y * 0.86, wheel, wheel, dark)));
  }
  for (const double z : {low, 0.5 * (low + height), height}) {
    for (const double s : {-1.0, 1.0}) frame.add(tube({{-hx, s * hy, z}, {hx, s * hy, z}}, 0.0135, 12)), frame.add(tube({{s * hx, -hy, z}, {s * hx, hy, z}}, 0.0135, 12));
  }
  frame.add(rounded_box(hx, hy, 0.004, 0.002, 1), 0, 0, low);
  parts.push_back(frame.part(zinc, {"metal_2", 0.4, 0.6})), parts.push_back(black.part(dark, {"rubber", 0.1, 0.15}));
  for (int k = 0; k < 4; ++k) {
    const double a = k * kPi / 2.0, half = k % 2 == 0 ? hx : hy, off = k % 2 == 0 ? hy : hx, dent = v.uniform(0.0, 0.035) /* 면마다 눌린 자리가 다르다 */, at = v.uniform(-0.5, 0.5);
    Mesh wire;
    const int nx = 8, nz = 8;
    for (int j = 0; j <= nz; ++j) for (int i = 0; i <= nx; ++i) {
      const double x = half * (2.0 * i / nx - 1.0), z = low + (height - low) * j / nz, push = dent * std::exp(-std::pow((x / half - at) / 0.4, 2.0) - std::pow((z / height - 0.45) / 0.25, 2.0));
      wire.positions.push_back({static_cast<float>(x), static_cast<float>(-off - push), static_cast<float>(z)}), wire.normals.push_back({0, -1, 0}), wire.uvs.push_back({static_cast<float>(x), static_cast<float>(z)});
    }
    for (int j = 0; j < nz; ++j) for (int i = 0; i < nx; ++i) {
      const auto id = [&](int di, int dj) { return static_cast<std::uint32_t>((j + dj) * (nx + 1) + i + di); };
      for (const std::uint32_t n : {id(0, 0), id(1, 0), id(1, 1), id(0, 0), id(1, 1), id(0, 1), id(0, 0), id(1, 1), id(1, 0), id(0, 0), id(0, 1), id(1, 1)}) wire.indices.push_back(n);  // 안에서도 보이게 양면
    }
    parts.push_back(mesh_part(std::make_shared<const Mesh>(std::move(wire)), 0, 0, 0, {0.8, 0.81, 0.82}, a).with({"wire_mesh.png", 0.2, 0.5}).rough(0.4));
    parts.push_back(hidden(box(k % 2 == 0 ? 0.0 : (k == 1 ? hx : -hx), k % 2 == 1 ? 0.0 : (k == 0 ? -hy : hy), half, 0.004, low, height - low, zinc, true, a)));
  }
  parts.push_back(hidden(box(0, 0, hx, hy, low - 0.01, 0.014, zinc)));
  return parts;
}
}  // namespace srf_simulator
