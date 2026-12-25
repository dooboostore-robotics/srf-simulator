#pragma once
// 물건들이 같이 쓰는 부속: 나사 · 바퀴 · 발 · 관 · 방석. 모두 메시 (화면용) 이고 치수는 m
#include <functional>
#include <memory>
#include <vector>

#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator::fittings {

// 같은 재질의 조각을 한 메시로 모은다 (그리는 횟수가 준다)
class Pile {
 public:
  // roll (x) → pitch (y) → yaw (z) 차례로 돌려 (x, y, z) 에
  Pile& add(const std::shared_ptr<const Mesh>& mesh, double x = 0.0, double y = 0.0, double z = 0.0, double yaw = 0.0, double pitch = 0.0, double roll = 0.0);
  [[nodiscard]] SolidPart part(Color color, const Surface& surface = {}) const;

 private:
  Mesh mesh_;
};

std::shared_ptr<const Mesh> tube(const std::vector<Vec3f>& path, double radius, int segments = 10);       // 관
std::shared_ptr<const Mesh> bar(const Vec3f& from, const Vec3f& to, double half_width, double half_height, double round = 0.003);  // 네모 관
std::shared_ptr<const Mesh> extrude(const std::vector<Vec2f>& side, double half_width);                   // 옆모습 (x, z), 반시계의 볼록한 꼴 → y 로 ±half_width
std::shared_ptr<const Mesh> bolt(double radius = 0.006);                                                 // 육각 머리 + 와셔 (바닥면 없음). 바닥이 z = 0, +z 로 솟는다
std::shared_ptr<const Mesh> ring(double radius, double thickness, int segments = 32);                     // z 둘레 고리 (핸들)
std::shared_ptr<const Mesh> tyre(double radius, double half_width, double hub, int segments = 22);                           // 축이 y, 가운데가 원점. 어깨가 둥글고 옆면이 안으로 든다
std::shared_ptr<const Mesh> rim(double radius, double half_width);                                        // 그 안의 휠의 +y 쪽 얼굴 (볼트 다섯)
std::shared_ptr<const Mesh> foot(double radius, double height);                                          // 높이를 맞추는 발: 고무 원판 + 나사 축 + 너트
// 칠이 벗겨진 자리 · 긁힌 자국: y = 일정한 옆면 (y 의 부호가 바깥) 의 네모 [x0, x1] × [z0, z1] 안에 seed 로 흩는다. 화면에만
void scuffs(std::vector<SolidPart>& out, Variation& v, int count, double x0, double x1, double z0, double z1, double y, Color bare);
// 모서리가 둥근 판을 촘촘히 나눈 것 (반폭, 가운데가 원점): map 으로 휜다 (방석 · 등받이). cell = 칸 크기
std::shared_ptr<const Mesh> pad(double hx, double hy, double hz, double round, double cell, const std::function<Vec3f(Vec3f)>& map = {});

// 모서리를 둥글린 판: 보이는 것은 메시, 부딪히는 것 · 광선에 맞는 것은 준 상자 그대로
void board(std::vector<SolidPart>& out, const SolidPart& box, double round = 0.003);
// 잎 하나: 원점에서 +x 로 뻗고 끝이 droop (m) 만큼 처진다. 가운데가 접히고 양면이다
std::shared_ptr<const Mesh> leaf(double length, double width, double droop, int segments = 4);
// 잎 뭉치: 반지름 radius 의 공 겉에서 바깥으로 난 잎 count 장 + 속의 어두운 덩어리. 가운데가 원점, seed 로 다르다
std::shared_ptr<const Mesh> bush(unsigned seed, double radius, int count, double length, double width);

}  // namespace srf_simulator::fittings
