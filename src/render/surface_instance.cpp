#include "srf_simulator/render/surface_instance.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

namespace srf_simulator::render {

// 렌더러 메시는 색이 재질 하나라, 꼭짓점 색은 텍스처로: 삼각형마다 2x2 텍셀 (꼭짓점 0 · 1 · 2 와 1·2 사이 보정)
//   에 UV 를 텍셀 가운데로 — 쌍선형이 삼각형 안에서 세 색을 섞는다. 삼각형은 블록 순서라 텍스처에서 이웃한 칸이 공간에서도 가깝다 (밉맵 번짐이 덜 보인다)
std::optional<Instance> surface_instance(std::span<const std::array<float, 3>> positions, std::span<const std::array<float, 3>> normals,
                                         std::span<const std::array<std::uint8_t, 3>> colors, std::span<const std::array<std::uint32_t, 3>> triangles) {
  if (triangles.empty()) return std::nullopt;
  const int count = static_cast<int>(triangles.size());
  const int cols = std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count)))));
  const int rows = (count + cols - 1) / cols;
  auto texture = std::make_shared<Texture>();
  texture->width = cols * 2, texture->height = rows * 2;
  texture->rgba.assign(static_cast<std::size_t>(texture->width) * static_cast<std::size_t>(texture->height) * 4, 255);
  auto mesh = std::make_shared<Mesh>();
  mesh->positions.reserve(triangles.size()), mesh->normals.reserve(triangles.size()), mesh->uvs.reserve(triangles.size());
  const float tw = static_cast<float>(texture->width), th = static_cast<float>(texture->height);
  for (int t = 0; t < count; ++t) {
    const auto& tri = triangles[static_cast<std::size_t>(t)];
    const int x = (t % cols) * 2, y = (t / cols) * 2;
    const auto texel = [&](int dx, int dy, const std::array<int, 3>& c) {
      std::uint8_t* px = &texture->rgba[(static_cast<std::size_t>(y + dy) * static_cast<std::size_t>(texture->width) + static_cast<std::size_t>(x + dx)) * 4];
      for (int k = 0; k < 3; ++k) px[k] = static_cast<std::uint8_t>(std::clamp(c[static_cast<std::size_t>(k)], 0, 255));
    };
    const auto color = [&](int i) {
      const auto& c = colors[tri[static_cast<std::size_t>(i)]];
      return std::array<int, 3>{c[0], c[1], c[2]};
    };
    const auto c0 = color(0), c1 = color(1), c2 = color(2);
    texel(0, 0, c0), texel(1, 0, c1), texel(0, 1, c2);
    texel(1, 1, {c1[0] + c2[0] - c0[0], c1[1] + c2[1] - c0[1], c1[2] + c2[2] - c0[2]});  // 1·2 모서리 가운데가 (c1 + c2) / 2 가 되게
    const auto p = [&](int i) {
      const auto& v = positions[tri[static_cast<std::size_t>(i)]];
      return F3{v[0], v[1], v[2]};
    };
    const auto n = [&](int i) {
      const auto& v = normals[tri[static_cast<std::size_t>(i)]];
      return F3{v[0], v[1], v[2]};
    };
    mesh->add({p(0), p(1), p(2)}, {n(0), n(1), n(2)},
              {UV{(static_cast<float>(x) + 0.5F) / tw, (static_cast<float>(y) + 0.5F) / th},
               UV{(static_cast<float>(x) + 1.5F) / tw, (static_cast<float>(y) + 0.5F) / th},
               UV{(static_cast<float>(x) + 0.5F) / tw, (static_cast<float>(y) + 1.5F) / th}});
  }
  mesh->finish();
  Instance instance;
  instance.mesh = std::move(mesh);
  instance.material.texture = std::move(texture);
  instance.material.specular = 0.05F;
  instance.material.emissive = 0.7F;  // 색은 카메라 RGB 그대로에 가깝게 (빛은 30 % 만 — 굴곡이 보일 만큼)
  return instance;
}

}  // namespace srf_simulator::render
