#pragma once
// USD 파일 (.usd · .usda · .usdc · .usdz) → 우리 물건: <folder>/<이름>/<이름>.yaml 과 그 옆의 메시 (.obj) · 그림. 그 뒤로 원본은 필요 없다.
//   모양 · 재질 (UsdPreviewSurface) · 무게 · 마찰 · 반발을 가져온다. 부딪히는 모양은 메시를 채워 보고 상자 · 원기둥 · 공 하나나 상자 여럿으로 만든다
//   (통처럼 빈 속은 빈 채로 남는다). 물건 하나 = 몸 하나: 관절은 굳는다. 움직임 (애니메이션) 은 안 가져온다.
#include <string>
#include <vector>

namespace srf_simulator {

struct UsdImport {
  std::string file;                // 만든 물건 파일
  std::vector<std::string> notes;  // 못 가져온 것 (사람에게 보일 글)
};

bool is_usd(const std::string& path);
// 같은 이름이 있으면 덮지 않고 이름_2 … 로 만든다. 못 읽으면 std::runtime_error, 만들다 만 폴더는 남기지 않는다
UsdImport import_usd(const std::string& usd, const std::string& folder);

}  // namespace srf_simulator
