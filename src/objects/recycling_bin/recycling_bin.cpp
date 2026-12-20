#include "srf_simulator/objects/recycling_bin/recycling_bin.hpp"

#include "srf_simulator/objects/solid/wear.hpp"

#include <cmath>

#include "srf_simulator/objects/apriltag/apriltag.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

RecyclingBin::RecyclingBin(int tag_id, unsigned seed, double inner_x, double inner_y, double bin_height)
    : Solid(worn(make_parts(tag_id, seed, inner_x, inner_y, bin_height), seed, Wear::plastic()), 0.0), inner_x_(inner_x), inner_y_(inner_y), bin_height_(bin_height) {}

std::vector<SolidPart> RecyclingBin::make_parts(int tag_id, unsigned seed, double inner_x, double inner_y, double bin_height) {
  Variation v(seed);
  const double hx = inner_x / 2.0, hy = inner_y / 2.0, wt = kWall;
  const Color white = v.shade({0.93, 0.93, 0.92}, 0.02);
  const Surface print{"plastic_1", 0.03, 0.2};  // 3D 프린트 결 (가는 줄) · 약한 광택
  std::vector<SolidPart> parts{
      box(0, -hy - wt / 2.0, hx + wt, wt / 2.0, 0.0, bin_height, white).with(print),   // 옆 (−y)
      box(0, hy + wt / 2.0, hx + wt, wt / 2.0, 0.0, bin_height, white).with(print),    // 옆 (+y)
      box(hx + wt / 2.0, 0, wt / 2.0, hy, 0.0, bin_height, white).with(print),         // 뒤 (+x)
      box(-hx - wt / 2.0, 0, wt / 2.0, hy, 0.0, kLip, white).with(print),              // 입구 턱 (−x)
      box(0, 0, hx, hy, 0.0, 0.006, {white[0] * 0.92, white[1] * 0.92, white[2] * 0.92}, false).with(print),  // 바닥
  };
  // 바닥에 긁힌 자국 (물품이 떨어지고 끌린 자리)
  for (int i = 0, n = v.pick(4); i < n; ++i) {
    parts.push_back(box(v.uniform(-hx * 0.7, hx * 0.7), v.uniform(-hy * 0.7, hy * 0.7), v.uniform(0.005, 0.02), 0.0006, 0.006, 0.0003,
                        {white[0] * 0.75, white[1] * 0.75, white[2] * 0.74}, false, v.uniform(-1.5, 1.5)));
  }
  if (tag_id > 0) parts.push_back(AprilTag::plate(tag_id, kTagSize, hx - 0.0005, 0.0, kTagZ, 3.14159265358979323846));  // 안쪽 뒷벽, 입구 쪽을 본다
  return parts;
}

std::vector<Wall> RecyclingBin::walls() const {
  const double hx = inner_x_ / 2.0, hy = inner_y_ / 2.0, wt = kWall, c = std::cos(pose.theta), s = std::sin(pose.theta);
  const auto at = [&](double lx, double ly, double half_x, double half_y, double h, bool lidar) {
    Wall w{pose.x + c * lx - s * ly, pose.y + s * lx + c * ly, half_x, half_y, h, lidar, pose.theta};
    return w;
  };
  return {at(0, -hy - wt / 2.0, hx + wt, wt / 2.0, bin_height_, true), at(0, hy + wt / 2.0, hx + wt, wt / 2.0, bin_height_, true),
          at(hx + wt / 2.0, 0, wt / 2.0, hy, bin_height_, true), at(-hx - wt / 2.0, 0, wt / 2.0, hy, kLip, false)};
}

}  // namespace srf_simulator
