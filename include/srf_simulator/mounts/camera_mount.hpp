#pragma once
// 시뮬 하드웨어가 시뮬레이터 로봇에 붙는 자리 — 카메라 (로봇에 달린 RGB · 깊이 카메라).
//   시뮬 로봇이 구현하고, 카메라 시뮬 (예: realsense-srf 의 시뮬 RealSense) 이 촬영 시점마다 장면 (render::SceneSource) 을 그려
//   실기 카메라 인터페이스로 내보낸다. 카메라 링크의 자세는 로봇 자세 · 관절값과 URDF 로 카메라 시뮬이 계산한다.
#include <array>
#include <cmath>
#include <mutex>
#include <functional>
#include <map>
#include <string>

#include "srf_engine/msgs.hpp"

namespace srf_simulator::mounts {

class CameraMount {
 public:
  virtual ~CameraMount() = default;
  // 촬영 주기마다 부른다 (시뮬레이션 스레드, 인자 = 시뮬레이션 시각). camera = 부르는 카메라 (this): 한 로봇에 여럿이면 저마다 제 콜백을 갖는다. 빈 함수면 그 카메라만 끊는다
  virtual void set_camera_callback(const void* camera, std::function<void(double time)> callback) = 0;
  [[nodiscard]] virtual srf_engine::msgs::Pose2D base_pose() const = 0;               // 로봇 바닥 (base_footprint) 자세
  [[nodiscard]] virtual std::map<std::string, double> joint_positions() const = 0;    // URDF 관절 이름 → 값
  [[nodiscard]] virtual double base_height() const { return 0.0; }                    // 바닥에서 base_footprint 까지 (떠 있는 로봇 — 드론)
  [[nodiscard]] virtual std::array<double, 2> base_tilt() const { return {0.0, 0.0}; }  // 몸의 roll · pitch (rad) — 손에 든 카메라
};

// 로봇이 촬영 주기를 세는 도우미: set_camera_callback 을 set() 으로 넘기고, tick 끝 (잠금 밖) 에서 step(time, dt) 를 부른다
class CameraClock {
 public:
  explicit CameraClock(double period = 1.0 / 30.0) : period_(period) {}
  void set(const void* camera, std::function<void(double)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (callback) callbacks_[camera] = std::move(callback);
    else callbacks_.erase(camera);
  }
  void step(double time, double dt) {
    accum_ += dt;
    if (accum_ + 1e-12 < period_) return;
    accum_ = std::fmod(accum_, period_);  // 0 으로 되돌리면 스텝만큼씩 늦는다
    std::map<const void*, std::function<void(double)>> callbacks;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      callbacks = callbacks_;
    }
    for (const auto& [camera, callback] : callbacks) callback(time);
  }

 private:
  double period_;
  double accum_ = 0.0;
  std::mutex mutex_;
  std::map<const void*, std::function<void(double)>> callbacks_;
};

}  // namespace srf_simulator::mounts
