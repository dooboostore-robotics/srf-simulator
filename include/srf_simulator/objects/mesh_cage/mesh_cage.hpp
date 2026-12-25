#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 철망 케이지 (안이 보이는 롤테이너): 관 틀 + 5 cm 눈의 용접 철망 네 면 + 쇠 바닥 + 캐스터 넷. 위가 열려 있다. seed 로 철망의 눌림 · 녹이 다르다.
//   철망은 그림 (구멍이 투명한 판) 이고 부딪히는 모양은 얇은 판이다: 라이다 · 깊이에는 막힌 벽으로 보인다
class MeshCage final : public Solid {
 public:
  explicit MeshCage(double length = 1.2, double width = 1.0, double height = 1.6, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "mesh_cage"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double width, double height, unsigned seed);
};

}  // namespace srf_simulator
