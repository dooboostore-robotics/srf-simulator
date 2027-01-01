#pragma once
// 시뮬 3D 라이다 (360° 회전 · 손에 드는 스캐너 · 로봇 위): 월드의 물리 형상 (MuJoCo) 에 광선을 쏴 sensor_msgs/PointCloud2 를 만든다.
//   기본값은 Livox Mid-360: 수평 360° × 수직 -7° ~ 52°, 초당 20 만 점 · 10 Hz (한 장 2 만 점), 0.1 ~ 40 m, 거리 σ 2 cm (제품 사양값 — 실기를 잰 값이 아니다).
//   무늬 (pattern):
//     NonRepetitive  머리가 한 장에 한 바퀴 돌고 (방위 = 시각), 높이는 황금비 수열로 흩는다 — 장마다 방위도 황금각만큼 비켜 같은 자리를 다시 안 쏜다 (Livox 비반복처럼 오래 볼수록 촘촘)
//     Rings          회전형 다선 라이다 (Velodyne · Ouster 꼴): rings 줄을 고르게, 방위 칸마다 한 번 — 장마다 같은 자리
//   점 필드 (velodyne_pointcloud · rslidar 와 같은 이름): x · y · z · intensity (FLOAT32) · time (FLOAT32, 장 시작 = header.stamp 에서 지난 초, 0 ~ 1/rate).
//   움직임: 한 장 (100 ms) 동안 걸음마다 센서 자세를 받아 광선마다 그 시각의 자세에서 쏜다 — 실기처럼 장 안에서 움직임이 번진다 (보정은 받는 쪽 몫, time 필드로).
//   shortcut: intensity 는 0 — 물리 형상에 반사율이 없다. 재질별 반사가 필요해지면 형상에 반사율을 싣는다.
//   shortcut: 장면 사본 (RaySnapshot) 은 장 끝에 한 번 — 장 안에서 움직이는 물체는 끝 자리로 보인다 (사무실처럼 멈춘 월드는 같다).
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf_engine/util/i18n/text.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/sim_plugin.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator::sensors {

struct Lidar3dOptions {
  enum class Pattern { NonRepetitive, Rings };
  Pattern pattern = Pattern::NonRepetitive;
  double min_elevation_deg = -7.0;  // 센서 좌표 (x 앞 · y 왼쪽 · z 위) 의 수평면에서
  double max_elevation_deg = 52.0;
  int points_per_scan = 20000;  // 쏘는 광선 수 (안 맞은 광선은 점이 없다)
  int rings = 32;               // Rings 만
  double rate_hz = 10.0;
  double min_range = 0.1, max_range = 40.0;
  double range_sigma = 0.02;  // 거리 잡음 σ (m), noisy 일 때
  bool noisy = true;
  std::uint32_t seed = 42;
  std::string frame_id = "livox_frame";
};

// 센서의 월드 자세: 회전 (열 = 센서 x · y · z 축) + 자리
struct SensorPose {
  std::array<std::array<double, 3>, 3> r{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  std::array<double, 3> t{};
};

struct LidarRay {
  std::array<double, 3> dir;  // 센서 좌표 단위 벡터
  float time;                 // 장 시작에서 (s)
};

// scan 번째 장의 광선 (시각 순서). 순수 계산 — 시험이 직접 부른다
inline std::vector<LidarRay> lidar_pattern(const Lidar3dOptions& o, std::uint64_t scan) {
  constexpr double kPi = 3.14159265358979323846, kGolden = 0.61803398874989484820;
  const double rad = kPi / 180.0, period = 1.0 / o.rate_hz;
  const double lo = o.min_elevation_deg * rad, hi = o.max_elevation_deg * rad;
  const int n = std::max(1, o.points_per_scan);
  std::vector<LidarRay> rays;
  rays.reserve(static_cast<std::size_t>(n));
  const auto add = [&](double azimuth, double elevation, double fraction) {
    const double ce = std::cos(elevation);
    rays.push_back({{ce * std::cos(azimuth), ce * std::sin(azimuth), std::sin(elevation)}, static_cast<float>(fraction * period)});
  };
  if (o.pattern == Lidar3dOptions::Pattern::Rings) {
    const int rings = std::max(1, o.rings), columns = std::max(1, n / rings);
    for (int c = 0; c < columns; ++c)
      for (int k = 0; k < rings; ++k)
        add(2.0 * kPi * c / columns, rings == 1 ? lo : lo + (hi - lo) * k / (rings - 1), static_cast<double>(c) / columns);
    return rays;
  }
  const double offset = std::fmod(static_cast<double>(scan) * kGolden, 1.0);  // 장마다 방위를 황금각만큼 비킨다
  const double slo = std::sin(lo), shi = std::sin(hi);
  for (int i = 0; i < n; ++i) {
    const std::uint64_t global = scan * static_cast<std::uint64_t>(n) + static_cast<std::uint64_t>(i);
    const double v = std::fmod(0.5 + static_cast<double>(global % 1000003ULL) * kGolden, 1.0);  // 높이: 넓이가 고르게 (sin 으로)
    const double fraction = static_cast<double>(i) / n;
    add(2.0 * kPi * std::fmod(fraction + offset, 1.0), std::asin(slo + (shi - slo) * v), fraction);
  }
  return rays;
}

// 광선을 쏴 클라우드를 만든다. poses: (장 시작에서 지난 초, 그때 센서 자세) 시각 순서 — 광선은 자기 시각 이전의 마지막 자세에서 쏜다.
//   own = 이 라이다의 통 (Physics::ray 처럼 그 몸 하나만 지나친다)
//   자세 조각마다 한 점에서 여러 광선 (RaySnapshot::rays = mj_multiRay): 사무실 (형상 909 개) 2 만 광선에 mj_ray 되풀이 292 ms → 26 ms (한 스레드, 2026-12-21)
inline srf_engine::msgs::PointCloud2 lidar_cast(RaySnapshot& world, const std::vector<LidarRay>& rays, const std::vector<std::pair<double, SensorPose>>& poses,
                                                const Lidar3dOptions& o, double stamp, std::uint64_t scan, int own = -1) {
  using srf_engine::msgs::PointField;
  srf_engine::msgs::PointCloud2 cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = o.frame_id;
  cloud.fields = {{"x", 0, PointField::FLOAT32, 1}, {"y", 4, PointField::FLOAT32, 1}, {"z", 8, PointField::FLOAT32, 1},
                  {"intensity", 12, PointField::FLOAT32, 1}, {"time", 16, PointField::FLOAT32, 1}};
  cloud.point_step = 20;
  cloud.is_dense = true;
  if (poses.empty() || rays.empty()) return cloud;
  constexpr std::array<unsigned char, 6> kGroups{1, 1, 1, 0, 0, 0};  // 환경 (0) · 로봇 (1) · 낮은 턱 (2)
  std::mt19937 rng(o.seed ^ static_cast<std::uint32_t>(scan * 7919U));  // 장마다 같은 잡음 (재현)
  std::normal_distribution<double> noise(0.0, o.range_sigma);
  cloud.data.reserve(rays.size() * cloud.point_step);
  std::vector<double> dirs, hits;
  std::size_t i = 0;
  for (std::size_t k = 0; k < poses.size() && i < rays.size(); ++k) {
    const double until = k + 1 < poses.size() ? poses[k + 1].first : 1e300;
    const SensorPose& p = poses[k].second;
    const std::size_t begin = i;
    dirs.clear();
    for (; i < rays.size() && rays[i].time < until; ++i) {
      const auto& d = rays[i].dir;
      for (int row = 0; row < 3; ++row) dirs.push_back(p.r[row][0] * d[0] + p.r[row][1] * d[1] + p.r[row][2] * d[2]);
    }
    world.rays(p.t, dirs, kGroups, o.max_range, hits, own);
    for (std::size_t j = 0; j < hits.size(); ++j) {
      const double hit = hits[j];
      if (!(hit >= o.min_range && hit <= o.max_range)) continue;
      const auto& ray = rays[begin + j];
      const double range = o.noisy ? hit + noise(rng) : hit;
      // 점은 센서 좌표, 그 광선의 시각 자리에서 (장 시작 자세로 옮기지 않는다 — 실기 드라이버와 같다)
      const float v[5] = {static_cast<float>(ray.dir[0] * range), static_cast<float>(ray.dir[1] * range), static_cast<float>(ray.dir[2] * range), 0.0F, ray.time};
      const std::size_t at = cloud.data.size();
      cloud.data.resize(at + sizeof(v));
      std::memcpy(cloud.data.data() + at, v, sizeof(v));
    }
  }
  cloud.width = static_cast<std::uint32_t>(cloud.data.size() / cloud.point_step);
  cloud.row_step = cloud.width * cloud.point_step;
  return cloud;
}

// 시뮬레이터 플러그인: 걸음마다 센서 자세를 모으고, 한 장 (1/rate) 이 차면 일꾼 스레드가 쏴서 on_cloud 로 넘긴다 (밀리면 최신 장만 남긴다)
class SimulatedLidar3d final : public SimPlugin {
 public:
  using PoseFn = std::function<SensorPose()>;                                    // 시뮬레이션 스레드: 지금 센서의 월드 자세
  using CloudFn = std::function<void(const srf_engine::msgs::PointCloud2&)>;  // 일꾼 스레드
  struct Stats {
    std::uint64_t scans = 0, dropped = 0;
    std::size_t last_points = 0;
    double cast_ms = 0.0;  // 최근 장들의 쏘기 평균 (장면 사본은 시뮬레이션 스레드가 장 끝에 한 번 만든다)
  };

  SimulatedLidar3d(Lidar3dOptions options, PoseFn pose, CloudFn on_cloud)
      : SimPlugin({"srf_simulator.lidar_3d", "3D LiDAR (sim)", "1.0", {}}), options_(std::move(options)), pose_(std::move(pose)), on_cloud_(std::move(on_cloud)) {}
  ~SimulatedLidar3d() override { shutdown(); }

  void initialize(SimHost& host, RobotSlot& robot) override {
    robot_ = &robot.robot();
    if (host.world().physics() == nullptr) {
      std::fputs(srf_engine::i18n::text("srf-simulator.lidar_3d.srf_simulator_lidar_3d_this").c_str(), stderr);
      return;
    }
    if (!worker_.joinable()) worker_ = std::thread([this] { loop(); });
    host.runner().add_listener([this](World& world) { step(world); });
  }
  void shutdown() override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    ready_.notify_all();
    if (worker_.joinable()) worker_.join();
  }
  [[nodiscard]] Stats stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
  }
  [[nodiscard]] std::string summary() const {
    char text[200];
    std::snprintf(text, sizeof(text), "%s %d rays/scan @%.0f Hz, elev %.0f..%.0f deg, range %.1f..%.0f m, sigma %s", options_.pattern == Lidar3dOptions::Pattern::Rings ? "rings" : "non-repetitive",
                  options_.points_per_scan, options_.rate_hz, options_.min_elevation_deg, options_.max_elevation_deg, options_.min_range, options_.max_range,
                  options_.noisy ? (std::to_string(static_cast<int>(options_.range_sigma * 1000)) + "mm").c_str() : "off");
    return text;
  }

 private:
  struct Job {
    std::shared_ptr<RaySnapshot> world;
    std::vector<std::pair<double, SensorPose>> poses;
    double stamp = 0.0;
    int own = -1;
  };
  void step(World& world) {  // 시뮬레이션 스레드
    if (stopped()) return;
    const double now = world.time();
    if (scan_start_ < 0.0) scan_start_ = now;
    if (now - scan_start_ >= 1.0 / options_.rate_hz - 1e-9) {  // 한 장 끝: 장면 사본과 함께 넘긴다
      Job job{std::make_shared<RaySnapshot>(*world.physics()), std::move(poses_), scan_start_, own(*world.physics())};
      poses_.clear();
      scan_start_ = now;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (job_) ++stats_.dropped;
        job_ = std::move(job);
      }
      ready_.notify_one();
    }
    poses_.emplace_back(now - scan_start_, pose_());
  }
  // 이 라이다의 통: frame_id 의 링크, 없으면 로봇의 뿌리 몸. 물리 몸이 없는 로봇 (드론 · 손에 든 것) 은 -1
  [[nodiscard]] int own(const Physics& physics) const {
    if (robot_->body.empty()) return -1;
    const auto* wheeled = dynamic_cast<const robots::WheeledRobot*>(robot_);
    const int link = wheeled != nullptr ? physics.body(wheeled->name_prefix() + options_.frame_id) : -1;
    return link >= 0 ? link : physics.body(robot_->body);
  }
  [[nodiscard]] bool stopped() {
    std::lock_guard<std::mutex> lock(mutex_);
    return stop_;
  }
  void loop() {
    std::uint64_t scan = 0;
    double sum_ms = 0.0, sum_publish_ms = 0.0;
    int count = 0;
    for (;;) {
      Job job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [&] { return stop_ || job_.has_value(); });
        if (stop_) return;
        job = std::move(*job_);
        job_.reset();
      }
      const auto t0 = std::chrono::steady_clock::now();
      auto cloud = lidar_cast(*job.world, lidar_pattern(options_, scan), job.poses, options_, job.stamp, scan, job.own);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      ++scan, sum_ms += ms, ++count;
      std::uint64_t dropped = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.scans = scan;
        stats_.last_points = cloud.width;
        stats_.cast_ms = sum_ms / count;
        dropped = stats_.dropped;
      }
      if (scan == 1 || scan % 100 == 0) {  // 최근 100 장의 쏘기 평균 · 밀려 버린 장
        std::fputs(srf_engine::i18n::text("srf-simulator.lidar_3d.srf_simulator_lidar_3d_scans", static_cast<unsigned long long>(scan),
                     cloud.width, options_.points_per_scan, sum_ms / count, sum_publish_ms / count, static_cast<unsigned long long>(dropped)).c_str(), stderr);
        sum_ms = 0.0, sum_publish_ms = 0.0, count = 0;
      }
      const auto t1 = std::chrono::steady_clock::now();
      if (on_cloud_) on_cloud_(cloud);  // inline 실행기 (Context executor_threads 0) 면 받는 쪽 (ICP …) 이 여기서 돈다 — 그만큼 다음 장이 밀린다
      sum_publish_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
    }
  }

  Lidar3dOptions options_;
  PoseFn pose_;
  CloudFn on_cloud_;
  const SimulatorRobot* robot_ = nullptr;               // 이 라이다를 단 로봇
  double scan_start_ = -1.0;                            // 시뮬레이션 스레드만
  std::vector<std::pair<double, SensorPose>> poses_;  // 시뮬레이션 스레드만
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<Job> job_;
  bool stop_ = false;
  Stats stats_;
  std::thread worker_;
};

}  // namespace srf_simulator::sensors
