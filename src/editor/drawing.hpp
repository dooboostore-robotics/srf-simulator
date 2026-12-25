#pragma once
// 파일 하나를 그림으로: 3D 화면 · 목록의 작은 그림 · 끌어 오는 동안의 모습이 같이 쓴다
#include <QImage>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator::editor {

using RobotMeshes = std::map<std::string, std::shared_ptr<render::RobotMesh>>;  // urdf → 메시

// 물건 파일 하나를 원점에 놓은 월드. 틀리면 std::runtime_error
WorldConfig alone(const std::string& object, const Packages& packages, const Texts& texts);
render::Lighting lighting_of(const LightingConfig& light);
// 월드 안의 물건 하나 (URDF 면 그 메시로)
void draw_object(const WorldObject& object, const ObjectConfig& config, int id, RobotMeshes& meshes, std::vector<render::Instance>& out, std::vector<render::Instance>& overhead);
const ObjectConfig* config_of(const WorldConfig& world, const WorldObject& object);  // 그 물건이 든 맨 위 물건

struct Box {
  render::Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
  void add(const render::Instance& instance);
  [[nodiscard]] bool empty() const { return high.x < low.x; }
  [[nodiscard]] render::Vec3 middle() const { return {(low.x + high.x) / 2, (low.y + high.y) / 2, (low.z + high.z) / 2}; }
  [[nodiscard]] double span() const;  // 대각선
};

// 작은 그림 (CPU 로 그린다: 어느 스레드에서나)
QImage picture_of(const std::string& path, bool world, const Packages& packages, int width, int height);

}  // namespace srf_simulator::editor
