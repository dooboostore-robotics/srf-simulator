#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 원목 마루 바닥 (눈에만 보인다: 물리의 바닥은 World 가 이미 가진다). seed 로 마루 종류 (srf-simulator data/textures/floor_N) 와 색 바램이 다르다
class ParquetFloor final : public Solid {
 public:
  explicit ParquetFloor(double width = 22.0, double depth = 14.0, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "parquet_floor"; }

 private:
  static std::vector<SolidPart> make_parts(double width, double depth, unsigned seed);
};

}  // namespace srf_simulator
