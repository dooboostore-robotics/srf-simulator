#pragma once
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"

namespace srf_simulator::render {

// COLLADA (.dae) 메시 파일: 로봇의 URDF 가 겉모습에 흔히 쓴다. 재질마다 메시 하나, 색은 그 재질의 확산색. 그림 (texture) 과 뼈대는 읽지 않는다
class ColladaFile {
 public:
  struct Part {
    std::shared_ptr<const Mesh> mesh;
    std::optional<Color> color;  // 재질이 없거나 색 대신 그림이면 비어 있다
  };

  // 길이는 파일의 unit 대로 m 로 바꾸고 scale 을 곱한다. up_axis 는 안 본다 (RViz 처럼): URDF 의 자리는 파일에 적힌 좌표로 맞춰 놓은 것이다. 못 읽으면 std::runtime_error (경로와 까닭)
  ColladaFile(const std::string& path, const std::array<double, 3>& scale);

  [[nodiscard]] const std::vector<Part>& parts() const { return parts_; }

 private:
  std::vector<Part> parts_;
};

}  // namespace srf_simulator::render
