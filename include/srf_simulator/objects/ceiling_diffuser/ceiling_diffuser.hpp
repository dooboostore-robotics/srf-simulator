#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 둥근 천장 공조 디퓨저: 바깥 판 · 층층이 들어간 고리 셋 · 가운데 판 (천장)
class CeilingDiffuser final : public Solid {
 public:
  explicit CeilingDiffuser(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ceiling_diffuser"; }

 private:
  static std::vector<SolidPart> make_parts(double level);
};

}  // namespace srf_simulator
