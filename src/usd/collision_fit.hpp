#pragma once
// 삼각형 → 부딪히는 모양. 칸으로 나눠 겉을 칠하고 밖에서 물을 부어 안 닿은 곳이 속이다: 열린 통은 비고, 닫힌 캔은 찬다
#include <array>
#include <vector>

namespace srf_simulator::usd_import {

struct Fit {
  enum class Kind { Box, Cylinder, Sphere } kind = Kind::Box;
  std::array<double, 3> center{}, size{};  // 감싸는 상자 (m)
  int axis = 2;                            // Cylinder 의 축
};
struct Solid {
  std::vector<Fit> shapes;
  double volume = 0.0;  // 찬 곳 (m³)
};
Solid fit_collision(const std::vector<std::array<double, 3>>& corners);  // 삼각형 셋씩

}  // namespace srf_simulator::usd_import
