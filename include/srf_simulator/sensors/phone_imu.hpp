#pragma once
// 로봇 · 손 카메라에 붙인 폰의 IMU: 몸이 실제로 움직인 자세에서 회전 속도 · 가속도 · 방향을 구하고, 폰 MEMS 의 잡음, 폰의 시계, 케이블 지연을 더한다.
//   폰 드라이버의 sim/ (iphone-srf · android-srf) 이 같이 쓴다 — 거기서 앱의 프로토콜로 바꿔 진짜 노드에 보낸다.
//   축은 폰 것 (Android SensorEvent · iOS Core Motion 이 같다): x 화면 오른쪽 · y 화면 위 · z 화면 밖. rpy 0 이면 몸의 앞 · 왼쪽 · 위와 같다.
//   MuJoCo 의 센서를 안 쓴다: 손에 든 몸 (robots::Drone) 은 물리 몸이 없고, 손 흔들림은 base_tilt 로만 나온다 — 모든 로봇이 가진 CameraMount 의 자세를 미분한다.
//   잡음 (흰 잡음 · 바이어스의 흔들림) = Bosch BMI160 을 111 시간 가만히 두고 잰 값 (TUM VI, Schubert et al. 2018, arXiv:1804.06120). 폰에 흔히 드는 급이다.
//   시작 바이어스 · 지연 · 시계 오차는 잰 값이 아니라 가정이다 (아래 칸마다).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <random>
#include <vector>

#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_simulator/mounts/camera_mount.hpp"

namespace srf_simulator::sensors {

struct PhoneImuOptions {
  // 폰이 붙은 자리: 몸의 기준 (base_pose + base_height + base_tilt) 에서
  std::array<double, 3> position{};  // m
  std::array<double, 3> rpy{};       // rad, URDF 와 같은 차례
  double rate = 100.0;               // Hz
  std::uint32_t seed = 42;
  bool noisy = true;
  double gyro_noise = 8.0e-5;       // rad/s/√Hz (TUM VI)
  double acceleration_noise = 1.4e-3;  // m/s²/√Hz (TUM VI)
  double gyro_walk = 2.2e-6;        // rad/s²/√Hz (TUM VI)
  double acceleration_walk = 8.6e-5;   // m/s³/√Hz (TUM VI)
  double gyro_bias = 0.002;         // rad/s, 시작 바이어스의 σ (가정: OS 가 보정하고 남은 0.1 °/s 쯤)
  double acceleration_bias = 0.05;  // m/s², 시작 바이어스의 σ (가정)
  double clock_offset = 5000.0;     // s: 시작할 때 폰 시계 - 시뮬레이션 시계
  double clock_ppm = 20.0;          // 폰 시계가 빠른 정도 (가정: 수정 발진기의 흔한 오차)
  // 잰 때부터 PC 에 닿기까지 (가정). 시뮬레이션 한 걸음 (10 ms) 보다 촘촘할 수는 없다: 값은 다음 자세를 봐야 나오고 걸음마다 넘긴다
  double delay = 0.003;   // s
  double jitter = 0.002;  // s, 반쪽 정규 분포의 σ
};

class PhoneImu {
 public:
  struct Values {
    srf_engine::msgs::Vector3 angular_velocity;  // rad/s
    srf_engine::msgs::Vector3 acceleration;      // m/s², 움직임만
    srf_engine::msgs::Vector3 gravity;           // m/s², 가만히 둔 가속도계가 읽는 것 (위쪽 +9.81)
    srf_engine::msgs::Quaternion orientation;    // 월드에서 본 폰
  };
  struct Reading {
    double time = 0.0;        // 잰 때, 시뮬레이션 시계
    double phone_time = 0.0;  // 같은 때, 폰의 시계
    Values truth;
    Values measured;          // orientation 은 참값 그대로 (방향 오차는 앱마다 다르다 — 드라이버의 sim 이 더한다)
  };

  explicit PhoneImu(PhoneImuOptions options = {}) : options_(options), random_(options.seed) {
    if (!options_.noisy) return;
    for (double& bias : gyro_bias_) bias = options_.gyro_bias * normal();
    for (double& bias : acceleration_bias_) bias = options_.acceleration_bias * normal();
  }

  // 시뮬레이션 걸음마다 부른다. 이때까지 PC 에 닿은 것을 차례로 준다
  [[nodiscard]] std::vector<Reading> step(double time, const mounts::CameraMount& mount) {
    const auto base = mount.base_pose();
    const auto [roll, pitch] = mount.base_tilt();
    return step(time, {{base.x, base.y, mount.base_height()}, srf_engine::math::from_rpy(roll, pitch, base.theta)});
  }
  [[nodiscard]] std::vector<Reading> step(double time, const srf_engine::msgs::Transform& world_from_base) {
    using namespace srf_engine;
    if (!knots_.empty() && time <= knots_.back().time) return {};
    const msgs::Transform mounted{{options_.position[0], options_.position[1], options_.position[2]},
                                  math::from_rpy(options_.rpy[0], options_.rpy[1], options_.rpy[2])};
    knots_.push_back({time, math::compose(world_from_base, mounted)});
    if (knots_.size() > 4) knots_.pop_front();
    if (knots_.size() == 4) {
      if (next_ <= knots_[1].time) next_ = knots_[2].time - 1e-6;  // 걸음과 맞물려 잰다: 값이 가장 일찍 (한 걸음 뒤) 나온다
      for (; next_ <= knots_[2].time; next_ += 1.0 / options_.rate) measure(next_);
    }
    std::vector<Reading> arrived;
    while (!on_the_way_.empty() && on_the_way_.front().arrival <= time) {
      arrived.push_back(on_the_way_.front().reading);
      on_the_way_.pop_front();
    }
    return arrived;
  }

 private:
  struct Knot {
    double time;
    srf_engine::msgs::Transform pose;
  };
  struct Sent {
    double arrival;
    Reading reading;
  };

  double normal() { return std::normal_distribution<double>(0.0, 1.0)(random_); }

  // a 에서 b 까지 평균 회전 속도 (폰 좌표): 두 자세 가운데 시각의 값
  static srf_engine::msgs::Vector3 turning(const Knot& a, const Knot& b) {
    using namespace srf_engine;
    auto q = math::multiply(math::conjugate(a.pose.rotation), b.pose.rotation);
    if (q.w < 0.0) q = {-q.x, -q.y, -q.z, -q.w};
    const double sine = std::hypot(q.x, q.y, q.z);
    const double scale = (sine < 1e-12 ? 2.0 : 2.0 * std::atan2(sine, q.w) / sine) / (b.time - a.time);
    return {q.x * scale, q.y * scale, q.z * scale};
  }
  // b 에서의 가속도 (월드)
  static srf_engine::msgs::Vector3 bending(const Knot& a, const Knot& b, const Knot& c) {
    const auto& p = a.pose.translation;
    const auto& q = b.pose.translation;
    const auto& r = c.pose.translation;
    const double before = b.time - a.time, after = c.time - b.time, middle = 0.5 * (before + after);
    const auto one = [&](double x, double y, double z) { return ((z - y) / after - (y - x) / before) / middle; };
    return {one(p.x, q.x, r.x), one(p.y, q.y, r.y), one(p.z, q.z, r.z)};
  }
  static srf_engine::msgs::Vector3 between(const srf_engine::msgs::Vector3& a, const srf_engine::msgs::Vector3& b, double part) {
    return {a.x + (b.x - a.x) * part, a.y + (b.y - a.y) * part, a.z + (b.z - a.z) * part};
  }

  // knots_[1] 과 [2] 사이의 한 때. 회전 속도는 이웃 구간의 가운데 값들, 가속도는 두 자세의 값 사이를 곧게 잇는다
  void measure(double time) {
    using namespace srf_engine;
    const Knot &a = knots_[1], &b = knots_[2];
    const double part = (time - a.time) / (b.time - a.time);
    Reading r;
    r.time = time;
    r.phone_time = options_.clock_offset + time * (1.0 + 1e-6 * options_.clock_ppm);
    const auto here = turning(a, b);
    r.truth.angular_velocity = part < 0.5 ? between(turning(knots_[0], a), here, middle(time, knots_[0], a, b)) : between(here, turning(b, knots_[3]), middle(time, a, b, knots_[3]));
    r.truth.orientation = math::slerp(a.pose.rotation, b.pose.rotation, part);
    const auto to_phone = math::conjugate(r.truth.orientation);
    r.truth.acceleration = math::rotate(to_phone, between(bending(knots_[0], a, b), bending(a, b, knots_[3]), part));
    r.truth.gravity = math::rotate(to_phone, {0.0, 0.0, 9.80665});
    r.measured = r.truth;
    double arrival = time + options_.delay;
    if (options_.noisy) {
      const double root = std::sqrt(options_.rate);  // 흰 잡음은 재는 폭 (1/rate) 이 좁을수록 크다
      const auto add = [&](msgs::Vector3& v, std::array<double, 3>& bias, double white, double walk) {
        for (double& b2 : bias) b2 += walk / root * normal();
        v.x += bias[0] + white * root * normal();
        v.y += bias[1] + white * root * normal();
        v.z += bias[2] + white * root * normal();
      };
      add(r.measured.angular_velocity, gyro_bias_, options_.gyro_noise, options_.gyro_walk);
      add(r.measured.acceleration, acceleration_bias_, options_.acceleration_noise, options_.acceleration_walk);
      arrival += options_.jitter * std::abs(normal());
    }
    arrival_ = std::max(arrival_, arrival);  // 케이블은 차례를 바꾸지 않는다
    on_the_way_.push_back({arrival_, r});
  }
  // time 이 앞 구간의 가운데 (a–b) 와 뒤 구간의 가운데 (b–c) 사이 어디쯤인가
  static double middle(double time, const Knot& a, const Knot& b, const Knot& c) {
    const double first = 0.5 * (a.time + b.time), second = 0.5 * (b.time + c.time);
    return (time - first) / (second - first);
  }

  PhoneImuOptions options_;
  std::mt19937 random_;
  std::array<double, 3> gyro_bias_{}, acceleration_bias_{};
  std::deque<Knot> knots_;
  std::deque<Sent> on_the_way_;
  double next_ = -1.0;    // 다음에 잴 때
  double arrival_ = 0.0;  // 마지막 것이 닿는 때
};

}  // namespace srf_simulator::sensors
