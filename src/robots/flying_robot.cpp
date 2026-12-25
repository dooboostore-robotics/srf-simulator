#include "srf_simulator/robots/flying_robot.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_simulator::robots {

namespace i18n = srf_engine::i18n;

namespace {
std::string text_of(const std::string& path) {
  std::ifstream stream(path);
  std::stringstream text;
  text << stream.rdbuf();
  if (text.str().empty()) throw i18n::Error("srf-simulator.common.cannot_read_the_urdf_of", path.c_str());
  return text.str();
}
const FlyConfig& fly_of(const RobotConfig& robot) {
  if (!robot.fly) throw i18n::Error("srf-simulator.flying_robot.robots_has_no_fly", robot.name.c_str());
  return *robot.fly;
}
}  // namespace

FlyingRobot::FlyingRobot(const RobotConfig& robot, const std::string& urdf_path, bool noisy, std::optional<std::uint32_t> seed)
    : noisy_(noisy), rng_(seed ? *seed : std::random_device{}()), robot_(robot), fly_(fly_of(robot)), urdf_name_(srf_engine::parse_urdf(text_of(urdf_path)).name), visualizer_(text_of(urdf_path)),
      altitude_target_(std::clamp(fly_.altitude, 0.0, fly_.max_altitude)) {
  radius = robot.body.radius;
  height = robot.body.height;
  movable = false;
  if (noisy_) gyro_bias_ = std::normal_distribution<double>(0.0, robot.noise.gyro_bias)(rng_);
}

void FlyingRobot::apply(const RobotConfig& next) {
  if (!next.same_build(robot_)) throw i18n::Error("srf-simulator.flying_robot.robots_fly_cannot_change_once", next.name.c_str());
  SimulatorRobot::apply(next);
  robot_ = next;
}

void FlyingRobot::set_command(const srf_engine::msgs::Twist& command) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_ = command;
}

srf_engine::msgs::Twist FlyingRobot::command() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return command_;
}

void FlyingRobot::set_odom_callback(std::function<void(const srf_engine::msgs::Odometry&)> callback) { odom_callback_ = std::move(callback); }

RobotState FlyingRobot::state() const {
  RobotState result;
  result.command = command();
  result.visuals = visualizer_.visuals(pose, {}, z);
  return result;
}

void FlyingRobot::tick(double time, double dt) {
  if (dt <= 0.0) return;
  const srf_engine::msgs::Twist target = command();
  const double follow = 1.0 - std::exp(-dt / fly_.response_time);
  vx_ += (target.linear.x - vx_) * follow;
  vy_ += (target.linear.y - vy_) * follow;
  wz_ += (target.angular.z - wz_) * follow;
  altitude_target_ = std::clamp(altitude_target_ + target.linear.z * dt, 0.0, fly_.max_altitude);
  vz_ = std::clamp((altitude_target_ - z) / dt, -fly_.climb_speed, fly_.climb_speed);

  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  pose.x += (c * vx_ - s * vy_) * dt;
  pose.y += (s * vx_ + c * vy_) * dt;
  pose.theta = std::atan2(std::sin(pose.theta + wz_ * dt), std::cos(pose.theta + wz_ * dt));
  z += vz_ * dt;
  collide();

  // 추정: 잰 속도 (비율 오차 + 잡음, yaw 는 자이로 치우침) 를 쌓는다 → 실제 자세에서 조금씩 흘러간다. 높이는 거리 센서로 바로 잰다
  std::normal_distribution<double> normal(0.0, 1.0);
  const bool moving = std::hypot(vx_, vy_) > 1e-4 || std::abs(wz_) > 1e-4;
  const double mvx = noisy_ && moving ? vx_ * (1.0 + robot_.noise.speed_scale) + normal(rng_) * robot_.noise.speed_spread : vx_;
  const double mvy = noisy_ && moving ? vy_ * (1.0 - robot_.noise.speed_scale) + normal(rng_) * robot_.noise.speed_spread : vy_;
  const double mwz = noisy_ ? wz_ + gyro_bias_ + normal(rng_) * robot_.noise.gyro_spread : wz_;
  const double oc = std::cos(odom_yaw_), os = std::sin(odom_yaw_);
  odom_x_ += (oc * mvx - os * mvy) * dt;
  odom_y_ += (os * mvx + oc * mvy) * dt;
  odom_yaw_ = std::atan2(std::sin(odom_yaw_ + mwz * dt), std::cos(odom_yaw_ + mwz * dt));

  camera_clock_.step(time, dt);  // 카메라 시뮬이 이 시각의 장면을 찍는다
  odom_accum_ += dt;
  if (odom_accum_ + 1e-12 < fly_.odom_period || !odom_callback_) return;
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
void FlyingRobot::collide() {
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
