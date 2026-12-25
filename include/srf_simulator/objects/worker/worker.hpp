#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 작업자 (키 1.75 m): 안전모 · 조끼 · 작업복 · 안전화. 조각 (몸 · 허벅지 · 정강이와 발 · 팔) 을 관절로 잇고, 걸음마다 관절을 써 넣는다:
//   길 (path) 을 간 만큼 다리와 팔이 엇갈려 흔들린다. 서 있을 때는 task: stand, sort = 두 손을 앞으로 뻗어 번갈아 고른다 (시늉만: 집지 않는다), step = 한 발 내디딘 채. 앞이 +x. seed 로 살빛 · 옷 · 안전모 색 · 체격 · 자세 (task: any) 가 다르다
class Worker final : public Solid {
 public:
  enum class Piece { Body, Thigh, Shin, Arm };
  enum class Task { Stand, Sort, Step, Any };  // Any = seed 가 셋 가운데 고른다. path 로 걷는 동안은 모두 걷는다
  explicit Worker(Piece piece = Piece::Body, Task task = Task::Any, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "worker"; }
  void tick(double time, double dt) override;

 private:
  static std::vector<SolidPart> make_parts(Piece piece, unsigned seed);
  Task task_;
  double beat_, walked_ = 0.0, stride_ = 0.0;  // 손의 박자, 지난 걸음까지 간 거리, 걷는 정도 0 – 1
};

}  // namespace srf_simulator
