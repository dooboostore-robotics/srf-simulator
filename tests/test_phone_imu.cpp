// 폰 IMU (sensors/phone_imu.hpp): 식으로 아는 움직임에서 참값과 맞는지, 잡음의 크기 · 되풀이, 시계 · 지연
#include <cmath>
#include <vector>

#include "srf_simulator/sensors/phone_imu.hpp"
#include "test_framework.hpp"

namespace {
using srf_simulator::sensors::PhoneImu;
using srf_simulator::sensors::PhoneImuOptions;
namespace math = srf_engine::math;

std::vector<PhoneImu::Reading> run(PhoneImu& imu, double from, double to, const auto& pose) {
  std::vector<PhoneImu::Reading> out;
  for (int i = 0; from + 0.01 * i <= to + 1e-9; ++i) {
    const double t = from + 0.01 * i;
    for (const auto& r : imu.step(t, pose(t))) out.push_back(r);
  }
  return out;
}
srf_engine::msgs::Transform still(double) { return {}; }
}  // namespace

// 반지름 2 m 의 원을 1.5 rad/s 로 돌며, 폰은 몸에서 0.1 m 앞에 화면을 앞으로 (roll 90°) 붙었다
SRF_TEST(phone_imu_reads_the_motion_of_its_mount) {
  constexpr double kTurn = 1.5, kRadius = 2.0;
  PhoneImuOptions o;
  o.noisy = false, o.rate = 200.0, o.position = {0.1, 0.0, 0.0}, o.rpy = {0.5 * M_PI, 0.0, 0.0};
  PhoneImu imu(o);
  const auto readings = run(imu, 0.0, 3.0, [](double t) {
    return srf_engine::msgs::Transform{{kRadius * std::cos(kTurn * t), kRadius * std::sin(kTurn * t), 1.0}, math::from_yaw(kTurn * t)};
  });
  CHECK(readings.size() > 580 && readings.size() < 600);
  for (const auto& r : readings) {
    CHECK_NEAR(0.0, r.measured.angular_velocity.x, 1e-9);
    CHECK_NEAR(kTurn, r.measured.angular_velocity.y, 1e-9);  // 몸의 위 = 폰의 y
    CHECK_NEAR(-kTurn * kTurn * (kRadius + 0.1), r.measured.acceleration.x, 1e-3);  // 원의 가운데 쪽, 몸의 앞 = 바깥
    CHECK_NEAR(0.0, r.measured.acceleration.y, 1e-3);
    CHECK_NEAR(9.80665, r.measured.gravity.y, 1e-9);
  }
}

// 0.5 Hz 로 ±30° 흔든다: 그 시각의 참값과 0.2 % 안
SRF_TEST(phone_imu_is_exact_at_its_own_time) {
  constexpr double kSwing = 0.5, kPace = M_PI;
  PhoneImuOptions o;
  o.noisy = false, o.rate = 170.0;  // 걸음과 어긋나는 때에 잰다
  PhoneImu imu(o);
  for (const auto& r : run(imu, 0.0, 4.0, [](double t) { return srf_engine::msgs::Transform{{}, math::from_rpy(kSwing * std::sin(kPace * t), 0.0, 0.0)}; }))
    CHECK_NEAR(kSwing * kPace * std::cos(kPace * r.time), r.measured.angular_velocity.x, 0.002 * kSwing * kPace);
}

SRF_TEST(phone_imu_noise_has_the_given_size_and_repeats_with_the_seed) {
  PhoneImuOptions o;
  o.gyro_bias = o.gyro_walk = 0.0;
  PhoneImu a(o), b(o);
  o.seed = 7;
  PhoneImu c(o);
  const auto first = run(a, 0.0, 100.0, still), same = run(b, 0.0, 100.0, still), other = run(c, 0.0, 100.0, still);
  CHECK(first.size() == same.size() && first.size() > 9900);
  double square = 0.0;
  bool equal = true, different = false;
  for (std::size_t i = 0; i < first.size() && i < same.size() && i < other.size(); ++i) {
    square += first[i].measured.angular_velocity.x * first[i].measured.angular_velocity.x;
    equal = equal && first[i].measured.angular_velocity.x == same[i].measured.angular_velocity.x;
    different = different || first[i].measured.angular_velocity.x != other[i].measured.angular_velocity.x;
  }
  CHECK(equal);
  CHECK(different);
  CHECK_NEAR(8.0e-5 * 10.0, std::sqrt(square / static_cast<double>(first.size())), 3e-5);  // √100 Hz
}

SRF_TEST(phone_imu_clock_and_delay) {
  PhoneImuOptions o;
  o.clock_offset = 100.0, o.clock_ppm = 50.0;
  PhoneImu imu(o);
  double last = 0.0, arrived = 0.0;
  for (int i = 0; i <= 2000; ++i) {
    const double now = 0.01 * i;
    for (const auto& r : imu.step(now, still(now))) {
      CHECK(now - r.time >= o.delay && now - r.time < 0.05);
      CHECK(r.phone_time > last);
      last = r.phone_time, arrived = r.time;
    }
  }
  CHECK_NEAR(100.0 + arrived * (1.0 + 50e-6), last, 1e-9);
}
