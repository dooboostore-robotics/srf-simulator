#include "srf_simulator/objects/solid/fittings.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "srf_engine/math.hpp"

namespace srf_simulator::fittings {

namespace {
constexpr double kPi = 3.14159265358979323846;

std::shared_ptr<const Mesh> turned(const std::shared_ptr<const Mesh>& mesh, double roll) {  // z 축 회전체를 y 축으로 눕힌다
  Mesh out = *mesh;
  const double c = std::cos(roll), s = std::sin(roll);
  for (auto* list : {&out.positions, &out.normals})
    for (auto& p : *list) p = {p[0], static_cast<float>(c * p[1] - s * p[2]), static_cast<float>(s * p[1] + c * p[2])};
  return std::make_shared<const Mesh>(std::move(out));
}
}  // namespace

Pile& Pile::add(const std::shared_ptr<const Mesh>& mesh, double x, double y, double z, double yaw, double pitch, double roll) {
  const auto q = srf_engine::math::from_rpy(roll, pitch, yaw);
  Mesh placed = *mesh;
  for (auto& p : placed.positions) {
    const auto w = srf_engine::math::apply({{x, y, z}, q}, srf_engine::msgs::Vector3{p[0], p[1], p[2]});
    p = {static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z)};
  }
  for (auto& n : placed.normals) {
    const auto w = srf_engine::math::apply({{0, 0, 0}, q}, srf_engine::msgs::Vector3{n[0], n[1], n[2]});
    n = {static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z)};
  }
  mesh_.append(placed);
  return *this;
}

SolidPart Pile::part(Color color, const Surface& surface) const { return mesh_part(std::make_shared<const Mesh>(mesh_), 0, 0, 0, color).with(surface); }

std::shared_ptr<const Mesh> tube(const std::vector<Vec3f>& path, double radius, int segments) {
  const double dx = path.back()[0] - path.front()[0], dy = path.back()[1] - path.front()[1];
  return sweep(path, circle_section(radius, segments), std::hypot(dx, dy) < 1e-6 ? Vec3f{1, 0, 0} : Vec3f{0, 0, 1});
}

std::shared_ptr<const Mesh> bar(const Vec3f& from, const Vec3f& to, double half_width, double half_height, double round) {
  const bool upright = std::hypot(to[0] - from[0], to[1] - from[1]) < 1e-6;
  return sweep({from, to}, rounded_rect_section(half_width, half_height, round, 1), upright ? Vec3f{1, 0, 0} : Vec3f{0, 0, 1});
}

std::shared_ptr<const Mesh> extrude(const std::vector<Vec2f>& side, double half_width) {
  Mesh out;
  const auto push = [&](double x, double y, double z, Vec3f n, double u, double v) {
    out.positions.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)});
    out.normals.push_back({static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])});
    out.uvs.push_back({static_cast<float>(u), static_cast<float>(v)});
    return static_cast<std::uint32_t>(out.positions.size() - 1);
  };
  double cx = 0.0, cz = 0.0, along = 0.0;
  for (const auto& p : side) cx += p[0] / static_cast<double>(side.size()), cz += p[1] / static_cast<double>(side.size());
  for (std::size_t i = 0; i < side.size(); ++i) {
    const auto &a = side[i], &b = side[(i + 1) % side.size()];
    const double length = std::hypot(b[0] - a[0], b[1] - a[1]);
    const Vec3f n{(b[1] - a[1]) / length, 0.0, -(b[0] - a[0]) / length};
    const auto p = push(a[0], -half_width, a[1], n, -half_width, along), q = push(b[0], -half_width, b[1], n, -half_width, along + length);
    const auto r = push(b[0], half_width, b[1], n, half_width, along + length), s = push(a[0], half_width, a[1], n, half_width, along);
    out.indices.insert(out.indices.end(), {p, s, r, p, r, q});
    along += length;
    for (const double y : {-half_width, half_width}) {
      const Vec3f m{0.0, y < 0.0 ? -1.0 : 1.0, 0.0};
      const auto c = push(cx, y, cz, m, cx, cz), d = push(a[0], y, a[1], m, a[0], a[1]), e = push(b[0], y, b[1], m, b[0], b[1]);
      if (y < 0.0) out.indices.insert(out.indices.end(), {c, d, e});
      else out.indices.insert(out.indices.end(), {c, e, d});
    }
  }
  smooth_normals(out, 0.5);
  return std::make_shared<const Mesh>(std::move(out));
}

std::shared_ptr<const Mesh> bolt(double radius) {
  Pile out;  // 작아서 와셔는 원뿔대 하나, 바닥면은 없다
  out.add(lathe({{1.6 * radius, 0.0}, {radius, 0.25 * radius}}, 8)).add(wrapped_prism(radius, radius, 0.9 * radius, 6), 0, 0, 0.25 * radius).add(lathe({{radius, 0.0}, {0.0, 0.0}}, 6), 0, 0, 1.15 * radius);
  return out.part({}).mesh;
}

std::shared_ptr<const Mesh> ring(double radius, double thickness, int segments) { return sweep(arc({0, 0, 0}, radius, 0.0, 2.0 * kPi, segments), circle_section(thickness, 6), {0, 0, 1}, false); }

std::shared_ptr<const Mesh> tyre(double radius, double half_width, double hub, int segments) {
  const double shoulder = std::min(0.35 * half_width, 0.2 * radius), dish = 0.12 * half_width;
  return turned(lathe({{hub, -half_width + dish}, {hub + 0.3 * (radius - hub), -half_width}, {radius - shoulder, -half_width + 0.1 * shoulder}, 
                       {radius, -half_width + shoulder}, {radius, half_width - shoulder}, {radius - shoulder, half_width - 0.1 * shoulder},
                       {hub + 0.3 * (radius - hub), half_width}, {hub, half_width - dish}}, segments), kPi / 2.0);
}

std::shared_ptr<const Mesh> rim(double radius, double half_width) {
  Pile out;
  out.add(lathe({{0.0, 0.62 * half_width}, {0.32 * radius, 0.62 * half_width}, {0.36 * radius, 0.4 * half_width}, {0.8 * radius, 0.34 * half_width}, {0.88 * radius, 0.86 * half_width}, {radius, 0.86 * half_width}}, 18), 0, 0, 0, 0, 0, -kPi / 2.0);
  for (int i = 0; i < 5; ++i) {
    const double a = 2.0 * kPi * i / 5.0;
    out.add(wrapped_prism(0.07 * radius, 0.04 * radius, 0.07 * radius, 6), 0.56 * radius * std::cos(a), 0.36 * half_width, 0.56 * radius * std::sin(a), 0.0, 0.0, -kPi / 2.0);
  }
  return out.part({}).mesh;
}

std::shared_ptr<const Mesh> foot(double radius, double height) {
  Mesh out = *lathe({{0.0, 0.0}, {radius, 0.0}, {radius, 0.12 * radius}, {0.85 * radius, 0.3 * radius}, {0.3 * radius, 0.45 * radius}, {0.2 * radius, 0.45 * radius}, {0.2 * radius, height}, {0.0, height}}, 14);
  const Pile nut = Pile().add(wrapped_prism(0.42 * radius, 0.42 * radius, 0.3 * radius, 6), 0, 0, 0.55 * height).add(lathe({{0.42 * radius, 0.0}, {0.0, 0.0}}, 6), 0, 0, 0.55 * height + 0.3 * radius);
  out.append(*nut.part({}).mesh);
  return std::make_shared<const Mesh>(std::move(out));
}

void scuffs(std::vector<SolidPart>& out, Variation& v, int count, double x0, double x1, double z0, double z1, double y, Color bare) {
  for (int i = 0; i < count; ++i) {
    const bool line = v.chance(0.6);  // 긁힌 줄 · 벗겨진 조각
    const double w = line ? v.uniform(0.015, 0.06) : v.uniform(0.004, 0.012), h = line ? v.uniform(0.0008, 0.002) : v.uniform(0.003, 0.009);
    SolidPart mark = box(v.uniform(x0 + w, x1 - w), y, w, 0.0003, z0 + (z1 - z0) * std::pow(v.uniform(0.0, 1.0), 1.5), 2.0 * h, v.shade(bare, 0.15), false);  // 낮은 데가 더 많이 긁힌다
    mark.pitch = line ? v.uniform(-0.25, 0.25) : 0.0;
    mark.sensed = false;
    out.push_back(mark.rough(0.6));
  }
}

std::shared_ptr<const Mesh> pad(double hx, double hy, double hz, double round, double cell, const std::function<Vec3f(Vec3f)>& map) {
  const double r = std::min({round, hx, hy, hz});
  Mesh out = *warped(*grid_box(hx, hy, hz, cell), [&](Vec3f p) {
    const Vec3f inner{std::clamp(p[0], r - hx, hx - r), std::clamp(p[1], r - hy, hy - r), std::clamp(p[2], r - hz, hz - r)};
    const Vec3f d{p[0] - inner[0], p[1] - inner[1], p[2] - inner[2]};
    const double length = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (length > 1e-9) p = {inner[0] + d[0] / length * r, inner[1] + d[1] / length * r, inner[2] + d[2] / length * r};
    return map ? map(p) : p;
  });
  smooth_normals(out, 1.3);
  return std::make_shared<const Mesh>(std::move(out));
}

void board(std::vector<SolidPart>& out, const SolidPart& box, double round) {
  SolidPart seen = mesh_part(rounded_box(box.a, box.b, box.height / 2.0, std::min({round, 0.9 * box.a, 0.9 * box.b, 0.45 * box.height}), 2), box.x, box.y, box.z0 + box.height / 2.0, box.color, box.yaw).with(box.surface);
  seen.pitch = box.pitch;
  out.push_back(seen);
  out.push_back(hidden(box));
}

std::shared_ptr<const Mesh> leaf(double length, double width, double droop, int segments) {
  constexpr std::array<double, 5> kWide{0.12, 0.8, 1.0, 0.65, 0.0};
  const auto stride = static_cast<std::size_t>(4 / std::clamp(segments, 1, 4));
  Mesh out;
  for (const double face : {1.0, -1.0}) {
    const auto first = static_cast<std::uint32_t>(out.positions.size());
    for (std::size_t i = 0; i < kWide.size(); i += stride) {
      const double t = static_cast<double>(i) / 4.0, x = length * t, z = length * 0.25 * t * (1.0 - t) - droop * t * t, half = 0.5 * width * kWide[i];
      for (const double side : {-1.0, 0.0, 1.0}) {
        out.positions.push_back({static_cast<float>(x), static_cast<float>(side * half), static_cast<float>(z + (side == 0.0 ? 0.0 : 0.35 * half))});
        out.normals.push_back({0.0F, static_cast<float>(-0.33 * side * face), static_cast<float>(face)});
        out.uvs.push_back({static_cast<float>(x), static_cast<float>(side * half)});
      }
    }
    for (std::uint32_t i = 0; i < 4 / stride; ++i)
      for (std::uint32_t k = 0; k < 2; ++k) {
        const std::uint32_t a = first + 3 * i + k, b = a + 3, c = b + 1, d = a + 1;
        if (face > 0.0) out.indices.insert(out.indices.end(), {a, b, c, a, c, d});
        else out.indices.insert(out.indices.end(), {a, c, b, a, d, c});
      }
  }
  return std::make_shared<const Mesh>(std::move(out));
}

std::shared_ptr<const Mesh> bush(unsigned seed, double radius, int count, double length, double width) {
  Variation v(seed);
  Pile out;
  out.add(lumpy_sphere(0.66 * radius, 0.35, seed, 6));
  for (int i = 0; i < count; ++i) {
    const double z = 1.0 - 2.0 * (i + 0.5) / count, turn = 2.399963 * i + v.uniform(-0.3, 0.3), flat = std::sqrt(1.0 - z * z), root = radius * v.uniform(0.5, 0.95);
    const double lift = std::clamp(0.8 * std::asin(z) + v.uniform(-0.1, 0.5), -1.2, 1.45), k = v.uniform(0.75, 1.2);
    out.add(leaf(k * length, k * width, 0.3 * length, 2), root * flat * std::cos(turn), root * flat * std::sin(turn), root * z, turn + v.uniform(-0.5, 0.5), -lift, v.uniform(-0.4, 0.4));
  }
  return out.part({}).mesh;
}

}  // namespace srf_simulator::fittings
