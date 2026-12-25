#pragma once
#include <memory>
#include <string>

#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

// 메시 파일 → 메시 (길이 × scale = m). .obj (자리 · 법선 · 그림 좌표, 재질 파일은 안 읽는다) · .stl (이진 · 글: 그림 좌표가 없어 색만 먹는다).
//   못 읽으면 std::runtime_error (경로와 까닭)
std::shared_ptr<const Mesh> load_mesh(const std::string& path, double scale = 1.0);
void save_obj(const Mesh& mesh, const std::string& path);

}  // namespace srf_simulator
