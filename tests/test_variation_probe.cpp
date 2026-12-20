// 변화 시험 도우미가 동작하는지 (그룹별 시험 파일은 test_variation_<그룹>.cpp 로 이 도우미를 쓴다)
#include <memory>

#include "srf_simulator/objects/crate/crate.hpp"
#include "test_framework.hpp"
#include "variation.hpp"

SRF_TEST(variation_helper_counts_distinct_looks) {
  using srf_simulator::Crate;
  const auto same = [](unsigned) -> std::unique_ptr<srf_simulator::WorldObject> { return std::make_unique<Crate>(0.45, 0.4, 0u); };
  CHECK_EQ(1, variation::distinct_looks(same, 4));
}
