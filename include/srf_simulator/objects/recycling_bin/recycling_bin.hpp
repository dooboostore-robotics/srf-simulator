#pragma once
#include <vector>

#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 분리수거 수거함 (고정, 흰 3D 프린트 상자, 앞 (지역 −x) 이 열려 있다). 실측: 바깥 깊이 195 × 폭 245 × 높이 160 mm, 벽 3.1 mm, 입구 턱 25 mm.
//   종류는 안쪽 뒷벽 (지역 +x) 가운데 위쪽의 AprilTag (tag_id, 5.7 cm) 로 구분한다 — 30 캔 · 31 PET · 32 종이 (0 이면 붙이지 않는다).
//   seed: 흰 플라스틱 색 · 3D 프린트 결 · 바닥에 긁힌 자국이 수거함마다 조금 다르다
class RecyclingBin final : public Solid {
 public:
  static constexpr double kInnerX = 0.1888, kInnerY = 0.2388, kHeight = 0.16, kWall = 0.0031, kLip = 0.025, kTagSize = 0.057, kTagZ = 0.10;

  explicit RecyclingBin(int tag_id = 30, unsigned seed = 0, double inner_x = kInnerX, double inner_y = kInnerY, double bin_height = kHeight);
  [[nodiscard]] std::string kind() const override { return "recycling_bin"; }

  // 지금 자리 (pose) 의 충돌 · 라이다 상자: 옆 · 뒤 벽 셋 + 입구 턱 (라이다보다 낮아 라이다에는 안 보인다 — 안쪽 뒷벽까지 본다)
  [[nodiscard]] std::vector<Wall> walls() const;

  static std::vector<SolidPart> make_parts(int tag_id, unsigned seed, double inner_x, double inner_y, double bin_height);

 private:
  double inner_x_, inner_y_, bin_height_;
};

}  // namespace srf_simulator
