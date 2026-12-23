#pragma once
// 꼭짓점마다 색이 있는 면 (재구성한 메시 · surface.ply) → 그릴 조각
#include <array>
#include <cstdint>
#include <optional>
#include <span>

#include "srf_simulator/render/scene_renderer.hpp"

namespace srf_simulator::render {

// normals · colors 는 positions 와 같은 수, triangles 는 꼭짓점 번호 셋 (범위 안이어야 한다). 면이 없으면 nullopt
std::optional<Instance> surface_instance(std::span<const std::array<float, 3>> positions, std::span<const std::array<float, 3>> normals,
                                         std::span<const std::array<std::uint8_t, 3>> colors, std::span<const std::array<std::uint32_t, 3>> triangles);

}  // namespace srf_simulator::render
