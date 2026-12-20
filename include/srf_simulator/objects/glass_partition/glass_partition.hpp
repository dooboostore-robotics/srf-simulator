#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 유리 칸막이: 투명한 듯 광택 있는 유리 + 위아래 알루미늄 레일 + 1.2 m 마다 세로 기둥 (길이가 x)
class GlassPartition final : public Solid {
 public:
  explicit GlassPartition(double length = 5.0, double level = 2.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "glass_partition"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double level);
};

}  // namespace srf_simulator
