#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 비상구 유도등: 천장에 매단 상자, 초록 표시판이 빛나고 둘레를 초록빛으로 비춘다. seed 로 조금 기울어 있다 (천장)
class ExitSign final : public Solid {
 public:
  explicit ExitSign(double level = 2.9, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "exit_sign"; }

 private:
  static std::vector<SolidPart> make_parts(double level, unsigned seed);
};

}  // namespace srf_simulator
