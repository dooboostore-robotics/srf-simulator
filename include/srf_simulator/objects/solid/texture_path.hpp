#pragma once
#include <string>

namespace srf_simulator {

// srf-simulator data/textures/<name>.jpg 의 경로 (폴더는 CMake 가 SRF_SIMULATOR_TEXTURES 로 알려 준다). 그림은 CC0 (srf-simulator data/textures/LICENSE.md)
std::string texture_path(const std::string& name);

}  // namespace srf_simulator
