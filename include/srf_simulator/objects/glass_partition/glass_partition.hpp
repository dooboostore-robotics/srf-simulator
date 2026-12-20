#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 유리 칸막이: 투명한 듯 광택 있는 유리 (길이가 x). seed 로 틀 (없음 · 위아래 레일 · 위 레일) · 기둥 간격 · 서리 띠 · 출입문 칸이 정해진다
class GlassPartition final : public Solid {
 public:
  explicit GlassPartition(double length = 5.0, double level = 2.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "glass_partition"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double level, unsigned seed);
};

}  // namespace srf_simulator
