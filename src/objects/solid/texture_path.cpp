#include "srf_simulator/objects/solid/texture_path.hpp"

namespace srf_simulator {

// 확장자가 없으면 .jpg (재질 그림), 있으면 그대로 (접촉 그림자 같은 .png)
std::string texture_path(const std::string& name) {
  if (!name.empty() && name.front() == '/') return name;  // 설정 파일에서 푼 경로
  return std::string(SRF_SIMULATOR_TEXTURES) + "/" + name + (name.find('.') == std::string::npos ? ".jpg" : "");
}

}  // namespace srf_simulator
