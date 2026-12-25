#pragma once
#include <array>
#include <optional>

namespace srf_simulator {

// 눌리는 물건. 물건 파일에 soft 를 적은 것만 눌린다 (soft: {} = 그 물건의 보통 값). 안 적으면 단단하다
struct SoftConfig {
  std::optional<double> stiffness;  // N/m, 껍질 모서리 하나의 용수철 (축마다)
  std::optional<double> core;       // 끝까지 눌린 굵기 비 (0 – 1)
  std::optional<double> yield;      // m, 이보다 눌리면 눌린 자국이 남는다
  std::optional<double> residue;    // 반대쪽에서 펴도 남는 몫 (가장 깊던 자국의 비, 0 – 1). 없음 = 다 펴진다
  bool operator==(const SoftConfig&) const = default;
};

// 눌린 자리 하나: 물건을 감싼 상자의 모서리 여덟이 x · y 로 움직인다 (물건 기준)
struct Press {
  std::array<double, 3> at;  // m, 그 모서리
  int axis;                  // 0 = x, 1 = y
  double force;              // N, 누르는 힘 (용수철이 버티는 만큼)
  double moved;              // m, 지금 변위
  double kept;               // m, 지금까지 남아 있던 변위
  double deepest;            // m, 남은 것 가운데 가장 깊던 변위
};

}  // namespace srf_simulator
