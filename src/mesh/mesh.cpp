#include "srf_simulator/mesh/mesh.hpp"

#include <algorithm>
#include <cmath>
#include <random>


namespace srf_simulator {

namespace {

constexpr double kPi = 3.14159265358979323846;

Vec3f sub(Vec3f a, Vec3f b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3f add(Vec3f a, Vec3f b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec3f mul(Vec3f a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
double dot(Vec3f a, Vec3f b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3f cross(Vec3f a, Vec3f b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
Vec3f unit(Vec3f a) {
  const double n = std::sqrt(dot(a, a));
  return n > 1e-12 ? mul(a, 1.0 / n) : Vec3f{0, 0, 1};
}

std::uint32_t push(Mesh& m, Vec3f p, Vec3f n, Vec2f uv) {
  m.positions.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
  m.normals.push_back({static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])});
  m.uvs.push_back({static_cast<float>(uv[0]), static_cast<float>(uv[1])});
  return static_cast<std::uint32_t>(m.positions.size() - 1);
}

void quad(Mesh& m, std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) {
  m.indices.insert(m.indices.end(), {a, b, c, a, c, d});
}

}  // namespace

double Mesh::volume() const {
  double six = 0.0;
  for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
    const auto &a = positions[indices[i]], &b = positions[indices[i + 1]], &c = positions[indices[i + 2]];
    six += static_cast<double>(a[0]) * (static_cast<double>(b[1]) * c[2] - static_cast<double>(b[2]) * c[1]) + static_cast<double>(a[1]) * (static_cast<double>(b[2]) * c[0] - static_cast<double>(b[0]) * c[2]) +
           static_cast<double>(a[2]) * (static_cast<double>(b[0]) * c[1] - static_cast<double>(b[1]) * c[0]);
  }
  return std::abs(six) / 6.0;
}

void Mesh::append(const Mesh& other) {
  const auto base = static_cast<std::uint32_t>(positions.size());
  positions.insert(positions.end(), other.positions.begin(), other.positions.end());
  normals.insert(normals.end(), other.normals.begin(), other.normals.end());
  uvs.insert(uvs.end(), other.uvs.begin(), other.uvs.end());
  for (const auto i : other.indices) indices.push_back(base + i);
}

std::shared_ptr<const Mesh> rounded_box(double hx, double hy, double hz, double r, int steps) {
  r = std::clamp(r, 0.0, std::min({hx, hy, hz}));
  const Vec3f half{hx, hy, hz}, inner{hx - r, hy - r, hz - r};
  // 축마다 좌표: 둥근 부분은 각도로 고르게 (모서리가 매끈하게), 평평한 가운데는 양끝만
  const auto coords = [&](int axis) {
    std::vector<double> c;
    for (int i = 0; i <= steps; ++i) c.push_back(-inner[axis] - r * std::cos(kPi / 2.0 * i / std::max(1, steps)));
    for (int i = steps; i >= 0; --i) c.push_back(inner[axis] + r * std::cos(kPi / 2.0 * i / std::max(1, steps)));
    return c;
  };
  auto mesh = std::make_shared<Mesh>();
  // 여섯 면: 면 축 (f), 면 위 두 축 (u, v), 부호
  for (int f = 0; f < 3; ++f) {
    for (const double sign : {-1.0, 1.0}) {
      const int u = (f + 1) % 3, v = (f + 2) % 3;
      const auto cu = coords(u), cv = coords(v);
      const auto start = static_cast<std::uint32_t>(mesh->positions.size());
      for (std::size_t i = 0; i < cu.size(); ++i) {
        for (std::size_t j = 0; j < cv.size(); ++j) {
          Vec3f p{};
          p[f] = sign * half[f], p[u] = cu[i], p[v] = cv[j];
          Vec3f q{};
          for (int k = 0; k < 3; ++k) q[k] = std::clamp(p[k], -inner[k], inner[k]);
          const Vec3f d = sub(p, q);
          const Vec3f n = dot(d, d) > 1e-18 ? unit(d) : Vec3f{f == 0 ? sign : 0, f == 1 ? sign : 0, f == 2 ? sign : 0};
          push(*mesh, add(q, mul(n, r)), n, {p[u], p[v]});
        }
      }
      const auto cols = static_cast<std::uint32_t>(cv.size());
      for (std::uint32_t i = 0; i + 1 < cu.size(); ++i) {
        for (std::uint32_t j = 0; j + 1 < cols; ++j) {
          const std::uint32_t a = start + i * cols + j, b = start + (i + 1) * cols + j, c = b + 1, d = a + 1;
          if (sign > 0) quad(*mesh, a, b, c, d);
          else quad(*mesh, a, d, c, b);
        }
      }
    }
  }
  return mesh;
}

std::shared_ptr<const Mesh> lathe(const std::vector<Vec2f>& profile, int segments) {
  auto mesh = std::make_shared<Mesh>();
  if (profile.size() < 2) return mesh;
  // 높이 방향 길이 (uv v)
  std::vector<double> along{0.0};
  for (std::size_t i = 1; i < profile.size(); ++i) along.push_back(along.back() + std::hypot(profile[i][0] - profile[i - 1][0], profile[i][1] - profile[i - 1][1]));
  for (int s = 0; s <= segments; ++s) {
    const double a = 2.0 * kPi * s / segments, c = std::cos(a), sn = std::sin(a);
    for (std::size_t i = 0; i < profile.size(); ++i) {
      // 단면의 접선에서 바깥 법선 (r, z) → (dz, −dr)
      const auto& p0 = profile[i == 0 ? 0 : i - 1];
      const auto& p1 = profile[std::min(i + 1, profile.size() - 1)];
      double nr = p1[1] - p0[1], nz = -(p1[0] - p0[0]);
      const double len = std::hypot(nr, nz);
      if (len > 1e-12) nr /= len, nz /= len;
      push(*mesh, {profile[i][0] * c, profile[i][0] * sn, profile[i][1]}, {nr * c, nr * sn, nz}, {a * std::max(0.02, profile[i][0]), along[i]});
    }
  }
  const auto rows = static_cast<std::uint32_t>(profile.size());
  for (std::uint32_t s = 0; s < static_cast<std::uint32_t>(segments); ++s) {
    for (std::uint32_t i = 0; i + 1 < rows; ++i) quad(*mesh, s * rows + i, (s + 1) * rows + i, (s + 1) * rows + i + 1, s * rows + i + 1);
  }
  return mesh;
}

std::shared_ptr<const Mesh> wrapped_prism(double bottom_radius, double top_radius, double height, int sides,
                                          const std::function<double(double, double)>& radius_scale) {
  auto mesh = std::make_shared<Mesh>();
  sides = std::max(3, sides);
  const bool flat = sides <= 8, shaped = static_cast<bool>(radius_scale);
  const int rings = shaped ? 48 : 1;                                // 찌그러진 모양은 높이로도 잘게
  const int around = flat ? sides * (shaped ? 12 : 1) : (shaped ? std::max(sides, 72) : sides);
  const auto corner = [&](int j) {  // 각기둥 꼭짓점 사이를 곧게 (j = 둘레 칸)
    const double a = 2.0 * kPi * j / around;
    if (!flat) return std::array<double, 3>{std::cos(a), std::sin(a), a};
    const double step = 2.0 * kPi / sides, f = a / step - std::floor(a / step + 1e-9);
    const double a0 = std::floor(a / step + 1e-9) * step;
    const double x = (1 - f) * std::cos(a0) + f * std::cos(a0 + step), y = (1 - f) * std::sin(a0) + f * std::sin(a0 + step);
    return std::array<double, 3>{x, y, a};
  };
  for (int j = 0; j < around; ++j) {
    for (int r = 0; r < rings; ++r) {
      const double t0 = static_cast<double>(r) / rings, t1 = static_cast<double>(r + 1) / rings;
      const auto c0 = corner(j), c1 = corner(j + 1);
      const auto point = [&](const std::array<double, 3>& c, double t) {
        const double radius = (bottom_radius + (top_radius - bottom_radius) * t) * (shaped ? radius_scale(c[2], t) : 1.0);
        return Vec3f{c[0] * radius, c[1] * radius, t * height};
      };
      const Vec3f p00 = point(c0, t0), p10 = point(c1, t0), p11 = point(c1, t1), p01 = point(c0, t1);
      const double slope = (bottom_radius - top_radius) / std::max(1e-9, height);
      const auto radial = [&](const std::array<double, 3>& c) { return unit(Vec3f{c[0], c[1], slope}); };
      Vec3f n0 = radial(c0), n1 = radial(c1);
      if (shaped || flat) n0 = n1 = unit(cross(sub(p10, p00), sub(p01, p00)));  // 면 법선 (각기둥의 평평한 면)
      const double ua = static_cast<double>(j) / around, ub = static_cast<double>(j + 1) / around;
      quad(*mesh, push(*mesh, p00, n0, {ua, 1.0 - t0}), push(*mesh, p10, n1, {ub, 1.0 - t0}), push(*mesh, p11, n1, {ub, 1.0 - t1}), push(*mesh, p01, n0, {ua, 1.0 - t1}));
    }
  }
  if (shaped) smooth_normals(*mesh);  // 잘게 나눈 조각을 매끄럽게 잇는다 — 접힌 선 · 각기둥 모서리는 날카롭게 남는다
  return mesh;
}

std::shared_ptr<const Mesh> sweep(const std::vector<Vec3f>& path, const std::vector<Vec2f>& section, Vec3f up, bool caps) {
  auto mesh = std::make_shared<Mesh>();
  if (path.size() < 2 || section.size() < 3) return mesh;
  // 경로를 따라가는 틀 (평행 이동): 접선 t, 옆 x, 위 y
  std::vector<Vec3f> tangents, sides, ups;
  for (std::size_t i = 0; i < path.size(); ++i) {
    const Vec3f t = unit(sub(path[std::min(i + 1, path.size() - 1)], path[i == 0 ? 0 : i - 1]));
    tangents.push_back(t);
  }
  Vec3f y = up;
  if (std::fabs(dot(unit(y), tangents[0])) > 0.99) y = std::fabs(tangents[0][2]) < 0.9 ? Vec3f{0, 0, 1} : Vec3f{1, 0, 0};
  for (std::size_t i = 0; i < path.size(); ++i) {
    y = unit(sub(y, mul(tangents[i], dot(y, tangents[i]))));  // 접선에 수직으로 (앞 틀에서 이어 받아 비틀림이 적다)
    sides.push_back(unit(cross(y, tangents[i])));
    ups.push_back(y);
  }
  // 단면 둘레 길이 (uv u) · 경로 길이 (uv v)
  std::vector<double> around{0.0}, along{0.0};
  for (std::size_t k = 1; k <= section.size(); ++k) {
    const auto& a = section[k - 1];
    const auto& b = section[k % section.size()];
    around.push_back(around.back() + std::hypot(b[0] - a[0], b[1] - a[1]));
  }
  for (std::size_t i = 1; i < path.size(); ++i) along.push_back(along.back() + std::sqrt(dot(sub(path[i], path[i - 1]), sub(path[i], path[i - 1]))));
  // 단면 점마다 바깥 법선 (이웃 두 변의 법선 평균)
  const std::size_t n = section.size();
  std::vector<Vec2f> normals2(n);
  for (std::size_t k = 0; k < n; ++k) {
    const auto& prev = section[(k + n - 1) % n];
    const auto& next = section[(k + 1) % n];
    double nx = next[1] - prev[1], ny = -(next[0] - prev[0]);  // 반시계 다각형의 바깥
    const double len = std::hypot(nx, ny);
    normals2[k] = len > 1e-12 ? Vec2f{nx / len, ny / len} : Vec2f{0, 1};
  }
  for (std::size_t i = 0; i < path.size(); ++i) {
    for (std::size_t k = 0; k <= n; ++k) {
      const auto& s = section[k % n];
      const auto& sn = normals2[k % n];
      const Vec3f p = add(path[i], add(mul(sides[i], s[0]), mul(ups[i], s[1])));
      const Vec3f nn = unit(add(mul(sides[i], sn[0]), mul(ups[i], sn[1])));
      push(*mesh, p, nn, {around[k], along[i]});
    }
  }
  const auto ring = static_cast<std::uint32_t>(n + 1);
  for (std::uint32_t i = 0; i + 1 < path.size(); ++i) {
    for (std::uint32_t k = 0; k < n; ++k) quad(*mesh, i * ring + k, i * ring + k + 1, (i + 1) * ring + k + 1, (i + 1) * ring + k);
  }
  if (caps) {
    for (const bool end : {false, true}) {
      const std::size_t i = end ? path.size() - 1 : 0;
      const Vec3f nn = end ? tangents[i] : mul(tangents[i], -1.0);
      const auto center = push(*mesh, path[i], nn, {0, 0});
      std::vector<std::uint32_t> rim;
      for (std::size_t k = 0; k < n; ++k) {
        const auto& s = section[k];
        rim.push_back(push(*mesh, add(path[i], add(mul(sides[i], s[0]), mul(ups[i], s[1]))), nn, {s[0], s[1]}));
      }
      for (std::size_t k = 0; k < n; ++k) {
        const auto a = rim[k], b = rim[(k + 1) % n];
        if (end) mesh->indices.insert(mesh->indices.end(), {center, a, b});
        else mesh->indices.insert(mesh->indices.end(), {center, b, a});
      }
    }
  }
  return mesh;
}

namespace {
// 점 자리로 정해지는 부드러운 잡음 (같은 자리 = 같은 값, 이웃은 비슷): 사인 몇 개를 seed 위상으로 겹친다
double smooth_noise(Vec3f p, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 2.0 * kPi);
  double value = 0.0, amplitude = 1.0, frequency = 1.0, total = 0.0;
  for (int octave = 0; octave < 4; ++octave) {
    const Vec3f d = unit({std::cos(u(rng)), std::sin(u(rng)), std::cos(u(rng))});
    value += amplitude * std::sin(frequency * 6.0 * dot(p, d) + u(rng));
    total += amplitude;
    amplitude *= 0.5, frequency *= 2.1;
  }
  return value / total;
}
}  // namespace

void smooth_normals(Mesh& m, double crease) {
  std::vector<Vec3f> acc(m.positions.size(), {0, 0, 0});
  for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
    const auto& a = m.positions[m.indices[t]];
    const auto& b = m.positions[m.indices[t + 1]];
    const auto& c = m.positions[m.indices[t + 2]];
    const Vec3f n = cross(Vec3f{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, Vec3f{c[0] - a[0], c[1] - a[1], c[2] - a[2]});
    for (std::size_t k = 0; k < 3; ++k) acc[m.indices[t + k]] = add(acc[m.indices[t + k]], n);
  }
  // 같은 자리 (1 µm) 끼리 모은다
  std::vector<std::pair<std::array<long, 3>, std::uint32_t>> order(m.positions.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    order[i].second = static_cast<std::uint32_t>(i);
    for (std::size_t k = 0; k < 3; ++k) order[i].first[k] = std::lround(m.positions[i][k] * 1e6);
  }
  std::sort(order.begin(), order.end());
  const auto before = m.normals;
  const auto old = [&](std::uint32_t i) { return Vec3f{before[i][0], before[i][1], before[i][2]}; };
  const double similar = std::cos(crease);
  for (std::size_t from = 0, to = 0; from < order.size(); from = to) {
    while (to < order.size() && order[to].first == order[from].first) ++to;
    for (std::size_t i = from; i < to; ++i) {
      const std::uint32_t self = order[i].second;
      Vec3f sum = acc[self];
      for (std::size_t j = from; j < to; ++j)
        if (j != i && dot(old(self), old(order[j].second)) > similar) sum = add(sum, acc[order[j].second]);
      const Vec3f n = unit(sum);
      m.normals[self] = {static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2])};
    }
  }
}

std::shared_ptr<const Mesh> lumpy_sphere(double radius, double bumpiness, unsigned seed, int rings) {
  auto mesh = std::make_shared<Mesh>();
  const int segments = rings * 2;
  for (int r = 0; r <= rings; ++r) {
    const double lat = -kPi / 2.0 + kPi * r / rings;
    for (int s = 0; s <= segments; ++s) {
      const double lon = 2.0 * kPi * (s % segments) / segments;
      const Vec3f d{std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
      const double k = 1.0 + bumpiness * smooth_noise(d, seed);
      push(*mesh, mul(d, radius * k), d, {lon * radius, lat * radius});
    }
  }
  const auto row = static_cast<std::uint32_t>(segments + 1);
  for (std::uint32_t r = 0; r < static_cast<std::uint32_t>(rings); ++r) {
    for (std::uint32_t s = 0; s < static_cast<std::uint32_t>(segments); ++s) quad(*mesh, r * row + s, r * row + s + 1, (r + 1) * row + s + 1, (r + 1) * row + s);
  }
  // 위아래 끝 · 경도 이음매의 점들 (같은 자리) 까지 이어 매끄럽게
  smooth_normals(*mesh);
  return mesh;
}

std::shared_ptr<const Mesh> crumple(const Mesh& source, double amount, unsigned seed, double frequency) {
  auto mesh = std::make_shared<Mesh>(source);
  for (auto& p : mesh->positions) {
    const Vec3f q{p[0], p[1], p[2]};
    const Vec3f offset{smooth_noise(mul(q, frequency), seed), smooth_noise(mul(q, frequency), seed + 1), smooth_noise(mul(q, frequency), seed + 2)};
    for (int k = 0; k < 3; ++k) p[static_cast<std::size_t>(k)] += static_cast<float>(offset[static_cast<std::size_t>(k)] * amount);
  }
  smooth_normals(*mesh);
  return mesh;
}

std::shared_ptr<const Mesh> grid_box(double hx, double hy, double hz, double cell) {
  const Vec3f half{hx, hy, hz};
  auto mesh = std::make_shared<Mesh>();
  for (int f = 0; f < 3; ++f) {
    const int u = (f + 1) % 3, v = (f + 2) % 3;
    const auto nu = static_cast<std::uint32_t>(std::max(1.0, std::ceil(2.0 * half[u] / cell - 1e-9)));
    const auto nv = static_cast<std::uint32_t>(std::max(1.0, std::ceil(2.0 * half[v] / cell - 1e-9)));
    for (const double sign : {-1.0, 1.0}) {
      const auto start = static_cast<std::uint32_t>(mesh->positions.size());
      Vec3f p{}, n{};
      p[f] = sign * half[f], n[f] = sign;
      for (std::uint32_t i = 0; i <= nu; ++i) {
        for (std::uint32_t j = 0; j <= nv; ++j) {
          p[u] = half[u] * (2.0 * i / nu - 1.0), p[v] = half[v] * (2.0 * j / nv - 1.0);
          push(*mesh, p, n, {p[u] + half[u], p[v] + half[v]});
        }
      }
      for (std::uint32_t i = 0; i < nu; ++i) {
        for (std::uint32_t j = 0; j < nv; ++j) {
          const std::uint32_t a = start + i * (nv + 1) + j, b = a + nv + 1;
          if (sign > 0) quad(*mesh, a, b, b + 1, a + 1);
          else quad(*mesh, a, a + 1, b + 1, b);
        }
      }
    }
  }
  return mesh;
}

std::shared_ptr<const Mesh> warped(const Mesh& source, const std::function<Vec3f(Vec3f)>& map) {
  auto mesh = std::make_shared<Mesh>(source);
  for (auto& p : mesh->positions) {
    const Vec3f q = map({p[0], p[1], p[2]});
    p = {static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2])};
  }
  smooth_normals(*mesh);
  return mesh;
}

std::shared_ptr<const Mesh> creased(const Mesh& source, const std::vector<Crease>& creases, double pin) {
  auto mesh = std::make_shared<Mesh>(source);
  Vec3f lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
  for (const auto& p : mesh->positions)
    for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], static_cast<double>(p[k])), hi[k] = std::max(hi[k], static_cast<double>(p[k]));
  for (std::size_t i = 0; i < mesh->positions.size(); ++i) {
    auto& p = mesh->positions[i];
    const Vec3f q{p[0], p[1], p[2]};
    double d = 0.0;
    for (const auto& c : creases) {
      const Vec3f ab = sub(c.b, c.a);
      const double len2 = dot(ab, ab);
      const double t = len2 > 1e-12 ? std::clamp(dot(sub(q, c.a), ab) / len2, 0.0, 1.0) : 0.0;
      const Vec3f nearest{c.a[0] + ab[0] * t, c.a[1] + ab[1] * t, c.a[2] + ab[2] * t};
      const Vec3f off = sub(q, nearest);
      d = std::max(d, c.depth * std::max(0.0, 1.0 - std::sqrt(dot(off, off)) / c.width));  // 겹치면 깊은 쪽 (접힌 자국은 더해지지 않는다)
    }
    if (pin > 0.0) {  // 판 가장자리는 붙어 있다
      double edge = 1e9;
      for (int k = 0; k < 3; ++k)
        if (hi[k] - lo[k] > 1e-6) edge = std::min({edge, q[k] - lo[k], hi[k] - q[k]});
      d *= std::clamp(edge / pin, 0.0, 1.0);
    }
    const auto& n = mesh->normals[i];
    for (int k = 0; k < 3; ++k) p[static_cast<std::size_t>(k)] -= static_cast<float>(n[static_cast<std::size_t>(k)] * d);
  }
  smooth_normals(*mesh);
  return mesh;
}

std::vector<Vec2f> circle_section(double r, int segments) {
  std::vector<Vec2f> out;
  for (int i = 0; i < segments; ++i) out.push_back({r * std::cos(2.0 * kPi * i / segments), r * std::sin(2.0 * kPi * i / segments)});
  return out;
}

std::vector<Vec2f> rounded_rect_section(double half_w, double half_h, double r, int steps) {
  r = std::clamp(r, 0.0, std::min(half_w, half_h));
  std::vector<Vec2f> out;
  const std::array<Vec2f, 4> corners{{{half_w - r, half_h - r}, {-half_w + r, half_h - r}, {-half_w + r, -half_h + r}, {half_w - r, -half_h + r}}};
  for (int c = 0; c < 4; ++c) {
    for (int i = 0; i <= steps; ++i) {
      const double a = kPi / 2.0 * (c + static_cast<double>(i) / std::max(1, steps));
      out.push_back({corners[static_cast<std::size_t>(c)][0] + r * std::cos(a), corners[static_cast<std::size_t>(c)][1] + r * std::sin(a)});
    }
  }
  return out;
}

std::vector<Vec3f> bezier(Vec3f p0, Vec3f p1, Vec3f p2, Vec3f p3, int n) {
  std::vector<Vec3f> out;
  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / n, u = 1.0 - t;
    out.push_back(add(add(mul(p0, u * u * u), mul(p1, 3 * u * u * t)), add(mul(p2, 3 * u * t * t), mul(p3, t * t * t))));
  }
  return out;
}

std::vector<Vec3f> arc(Vec3f center, double radius, double from, double to, int n) {
  std::vector<Vec3f> out;
  for (int i = 0; i <= n; ++i) {
    const double a = from + (to - from) * i / n;
    out.push_back({center[0] + radius * std::cos(a), center[1] + radius * std::sin(a), center[2]});
  }
  return out;
}

}  // namespace srf_simulator
