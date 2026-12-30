#pragma once

namespace srf_simulator {

// 무른 물건 (비닐 · 종이 · 천). 물건 파일에 limp 를 적은 것만 접히고 구겨진다 (limp: {} = 보통 값)
struct LimpConfig {
  double cell = 0.028;       // m, 접히는 조각 하나의 크기: 손가락 사이에 셋은 들어가야 집힌다
  double stiffness = 0.002;  // N·m/rad, 접힌 금 하나가 버티는 용수철
  bool operator==(const LimpConfig&) const = default;
};

}  // namespace srf_simulator
