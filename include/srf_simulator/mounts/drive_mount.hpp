#pragma once
// 시뮬 하드웨어가 시뮬레이터 로봇에 붙는 자리 — 차동 구동 바닥 (바퀴 모터 둘) 과 바닥의 IMU.
//   시뮬 로봇이 구현하고, 하드웨어 레포의 sim/ (예: opencr-srf 의 시뮬 OpenCR) 이 이것만 보고 실기 모터 보드 인터페이스로 내보낸다.
#include <functional>

#include "srf_engine/msgs.hpp"

namespace srf_simulator::mounts {

class DriveMount {
 public:
  virtual ~DriveMount() = default;
  virtual void set_command(const srf_engine::msgs::Twist& command) = 0;  // 선속도 x · 각속도 z
  virtual void set_wheel_torque(bool enabled) { (void)enabled; }          // 끄면 바퀴가 손으로 굴러간다 (명령은 듣지 않는다). 힘이 없는 (운동학) 로봇은 무시한다
  [[nodiscard]] virtual double left_position() const = 0;    // 바퀴 각 (rad, 누적)
  [[nodiscard]] virtual double right_position() const = 0;
  [[nodiscard]] virtual double left_velocity() const = 0;    // rad/s
  [[nodiscard]] virtual double right_velocity() const = 0;
  // IMU 한 번 잴 때마다 부른다 (시뮬레이션 스레드). 빈 함수면 끊는다
  virtual void set_imu_callback(std::function<void(const srf_engine::msgs::Imu&)> callback) = 0;
};

}  // namespace srf_simulator::mounts
