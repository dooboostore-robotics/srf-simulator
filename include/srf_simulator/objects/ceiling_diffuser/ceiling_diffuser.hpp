#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 천장 공조 디퓨저 (천장). seed 로 모양 (둥근 고리 · 정사각 살창 · 긴 슬롯) 과 살 · 고리 개수가 다르다
class CeilingDiffuser final : public Solid {
 public:
  explicit CeilingDiffuser(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "ceiling_diffuser"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
