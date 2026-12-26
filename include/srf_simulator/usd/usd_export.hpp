#pragma once
// 우리 월드 · 물건 → USD 파일. 확장자가 형식이다: .usda (글) · .usd · .usdc (묶은 것) · .usdz (그림까지 파일 하나).
//   물건마다 Xform 하나: 보이는 메시 · 재질 (UsdPreviewSurface) · 부딪히는 모양 (보이지 않는 guide) · 무게 · 마찰 · 반발 · 관절 (UsdPhysics). m · kg · z 위
#include <string>
#include <vector>

#include "srf_simulator/config/world_config.hpp"

namespace srf_simulator {

struct UsdExport {
  std::string file;                // 쓴 파일
  std::vector<std::string> notes;  // 못 담은 것 (사람에게 보일 글)
};

// usdz 가 아니고 그림이 있으면 <이름>/<이름>.usda 와 textures/ 로 쓴다 (고른 폴더의 이름이 이미 그것이면 그대로). 못 쓰면 std::runtime_error
UsdExport export_usd(const WorldConfig& world, const std::string& file);

}  // namespace srf_simulator
