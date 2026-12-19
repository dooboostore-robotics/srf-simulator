#pragma once
// 시뮬 하드웨어가 시뮬레이터 로봇에 붙는 자리 — 라이다.
//   시뮬 로봇 (SimulatorRobot) 이 구현하고, 하드웨어 레포의 sim/ (예: lds03-srf 의 시뮬 LDS) 이 이것만 보고 실기 장치 인터페이스로 내보낸다.
//   로봇은 진실 스캔 (잡음 없음) 을 주고, 장치 특유의 잡음 · 빔 빠짐은 장치 시뮬이 더한다.
#include <functional>

#include "srf_engine/msgs.hpp"

namespace srf_simulator::mounts {

class LidarMount {
 public:
  virtual ~LidarMount() = default;
  // 로봇이 스캔 한 바퀴를 만들 때마다 부른다 (시뮬레이션 스레드). 빈 함수면 끊는다
  virtual void set_scan_callback(std::function<void(const srf_engine::msgs::LaserScan&)> callback) = 0;
};

}  // namespace srf_simulator::mounts
