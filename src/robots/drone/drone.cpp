#include "srf_simulator/robots/drone/drone.hpp"
#include "srf_simulator/roughness.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

#include "srf_engine/math.hpp"

namespace srf_simulator::robots {

Drone::Drone(bool noisy, std::optional<std::uint32_t> seed, double hover_altitude)
    : noisy_(noisy), rng_(seed ? *seed : std::random_device{}()), altitude_target_(std::clamp(hover_altitude, 0.0, kMaxAltitude)) {
  radius = kBodyRadius;
  height = kBodyHeight;
  mass = 0.8;
  movable = false;
  if (noisy_) gyro_bias_ = std::normal_distribution<double>(0.0, 0.002)(rng_);
}

void Drone::set_command(const srf_engine::msgs::Twist& command) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_ = command;
}

srf_engine::msgs::Twist Drone::command() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return command_;
}

void Drone::set_odom_callback(std::function<void(const srf_engine::msgs::Odometry&)> callback) { odom_callback_ = std::move(callback); }

RobotState Drone::state() const {
  RobotState result;
  result.command = command();
  const srf_engine::msgs::Transform base{{pose.x, pose.y, z}, srf_engine::math::from_yaw(pose.theta)};
  const auto visual = [&](RobotVisualType type, double x, double y, double dz) {
    RobotVisual v;
    v.type = type;
    v.roughness = roughness::kPlastic;
    v.transform = srf_engine::math::compose(base, {{x, y, dz}, {}});
    return v;
  };
  auto body = visual(RobotVisualType::Box, 0.0, 0.0, kBodyHeight / 2);
  body.size = {0.12, 0.12, 0.04};
  body.color = {0.20, 0.22, 0.26};
  result.visuals.push_back(body);
  auto camera = visual(RobotVisualType::Box, 0.07, 0.0, 0.015);  // 앞 표시
  camera.size = {0.03, 0.05, 0.03};
  camera.color = {0.85, 0.25, 0.20};
  result.visuals.push_back(camera);
  for (const double sx : {-1.0, 1.0}) {
    for (const double sy : {-1.0, 1.0}) {
      auto rotor = visual(RobotVisualType::Cylinder, sx * 0.09, sy * 0.09, kBodyHeight);
      rotor.radius = 0.06, rotor.length = 0.008, rotor.sides = 16;
      rotor.color = {0.60, 0.65, 0.72};
      result.visuals.push_back(rotor);
    }
  }
  return result;
}

void Drone::tick(double time, double dt) {
  if (dt <= 0.0) return;
  const srf_engine::msgs::Twist target = command();
  const double follow = 1.0 - std::exp(-dt / kResponse);
  vx_ += (target.linear.x - vx_) * follow;
  vy_ += (target.linear.y - vy_) * follow;
  wz_ += (target.angular.z - wz_) * follow;
  altitude_target_ = std::clamp(altitude_target_ + target.linear.z * dt, 0.0, kMaxAltitude);
  vz_ = std::clamp((altitude_target_ - z) / dt, -kClimbSpeed, kClimbSpeed);

  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  pose.x += (c * vx_ - s * vy_) * dt;
  pose.y += (s * vx_ + c * vy_) * dt;
  pose.theta = std::atan2(std::sin(pose.theta + wz_ * dt), std::cos(pose.theta + wz_ * dt));
  z += vz_ * dt;
  collide();

  // 추정: 잰 속도 (비율 오차 + 잡음, yaw 는 자이로 치우침) 를 쌓는다 → 실제 자세에서 조금씩 흘러간다. 높이는 거리 센서로 바로 잰다
  std::normal_distribution<double> normal(0.0, 1.0);
  const bool moving = std::hypot(vx_, vy_) > 1e-4 || std::abs(wz_) > 1e-4;
  const double mvx = noisy_ && moving ? vx_ * 1.01 + normal(rng_) * 0.02 : vx_;
  const double mvy = noisy_ && moving ? vy_ * 0.99 + normal(rng_) * 0.02 : vy_;
  const double mwz = noisy_ ? wz_ + gyro_bias_ + normal(rng_) * 0.005 : wz_;
  const double oc = std::cos(odom_yaw_), os = std::sin(odom_yaw_);
  odom_x_ += (oc * mvx - os * mvy) * dt;
  odom_y_ += (os * mvx + oc * mvy) * dt;
  odom_yaw_ = std::atan2(std::sin(odom_yaw_ + mwz * dt), std::cos(odom_yaw_ + mwz * dt));

  camera_clock_.step(time, dt);  // 카메라 시뮬이 이 시각의 장면을 찍는다
  odom_accum_ += dt;
  if (odom_accum_ + 1e-12 < kOdomPeriod || !odom_callback_) return;
  odom_accum_ = 0.0;
  srf_engine::msgs::Odometry odom;
  odom.header = {time, "odom"};
  odom.child_frame_id = "base_link";
  odom.pose.pose.position = {odom_x_, odom_y_, z};
  odom.pose.pose.orientation = srf_engine::math::from_yaw(odom_yaw_);
  odom.twist.twist.linear = {mvx, mvy, vz_};
  odom.twist.twist.angular = {0.0, 0.0, mwz};
  odom_callback_(odom);
}

// 자기 높이 (아랫면 z ~ 윗면) 에 걸리는 벽 · 물체에서만 밀려난다: 낮은 것은 넘어간다
void Drone::collide() {
  if (world == nullptr) return;
  std::tie(pose.x, pose.y) = world->push_out(pose.x, pose.y, radius, z);
  for (int iteration = 0; iteration < 4; ++iteration) {
    for (const auto& object : world->objects()) {
      if (object.get() == this || object->radius <= 0.0 || object->z + object->height <= z || object->z >= z + height) continue;
      if (const auto hit = circle_vs_circle(object->pose.x, object->pose.y, object->radius, pose.x, pose.y, radius))
        pose.x += hit->nx * hit->depth, pose.y += hit->ny * hit->depth;
    }
  }
}

}  // namespace srf_simulator::robots
