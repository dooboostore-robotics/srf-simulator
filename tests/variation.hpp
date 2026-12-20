#pragma once
// seed 에 따라 오브젝트의 형태 · 구조가 실제로 달라지는지 재는 도우미 (시험용).
//   모양 지문 = 부품마다 (종류 · 크기 · 자리 · 색 · 그림) 을 뭉갠 값. seed 마다 지문이 다르면 "다른 모양" 으로 센다.
//   footprint = 바닥에 닿는 x · y 범위 (부품 자리 ± 크기/2 의 바깥 상자) — 월드가 놓는 자리가 이 범위에 기대므로 seed 가 크게 바꾸지 않는다.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "srf_simulator/world.hpp"

namespace variation {

inline std::uint64_t look_hash(const srf_simulator::WorldObject& object) {
  std::vector<srf_simulator::RobotVisual> visuals;
  object.visuals(visuals);
  std::uint64_t h = 1469598103934665603ULL;
  const auto mix = [&h](double v) {
    h ^= static_cast<std::uint64_t>(std::llround(v * 1000.0));  // mm 단위로 구분
    h *= 1099511628211ULL;
  };
  for (const auto& v : visuals) {
    if (v.decal) continue;  // 얼룩 · 그림자는 모양이 아니다
    mix(static_cast<double>(static_cast<int>(v.type)));
    mix(v.transform.translation.x), mix(v.transform.translation.y), mix(v.transform.translation.z);
    for (double s : v.size) mix(s);
    mix(v.radius), mix(v.length);
    for (double c : v.color) mix(c * 10.0);
    for (char c : v.texture) mix(static_cast<double>(c) * 0.001);
    mix(v.mesh ? static_cast<double>(v.mesh->indices.size()) * 0.001 + static_cast<double>(v.mesh->positions.size()) * 0.0001 : 0.0);
  }
  return h;
}

// seeds 개 seed (0 ~ seeds-1) 로 만든 오브젝트 중 서로 다른 모양의 수
inline int distinct_looks(const std::function<std::unique_ptr<srf_simulator::WorldObject>(unsigned)>& make, int seeds = 8) {
  std::set<std::uint64_t> seen;
  for (int s = 0; s < seeds; ++s) seen.insert(look_hash(*make(static_cast<unsigned>(s))));
  return static_cast<int>(seen.size());
}

}  // namespace variation
