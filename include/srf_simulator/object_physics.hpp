#pragma once
// 물성: 물건 (Solid) · 바닥 · 벽이 어떻게 부딪히고 미끄러지나. 비운 칸은 코드의 값 그대로다 (아무것도 안 적으면 물리가 바뀌지 않는다)
#include <optional>
#include <string>

namespace srf_simulator {

// 두 면이 만나는 자리의 값. 마찰은 면 하나가 아니라 짝의 값이다
struct SurfacePhysics {
  std::optional<double> friction;             // 미끄럼 마찰 계수. MuJoCo 는 정지 · 운동 마찰을 나누지 않는다
  std::optional<double> torsional_friction;   // m, 닿은 채 제자리에서 도는 것을 막는 팔 길이
  std::optional<double> rolling_friction;     // m, 구르는 것을 막는 팔 길이 (구름 저항 계수 × 반지름)
  std::optional<double> restitution;          // 튄 빠르기 / 떨어진 빠르기, 0 이상 1 미만. 접촉의 감쇠로 흉내 낸다. 적으면 contact_time 은 0.005 가 보통
  std::optional<double> contact_time;         // s, 접촉이 풀리는 시간 (MuJoCo solref 의 timeconst): 작을수록 단단하다

  bool operator==(const SurfacePhysics&) const = default;
};

// 물건 하나. friction 은 닿는 모든 것과의 값이다: 적은 쪽이 안 적은 쪽을 이기고, 둘 다 적었으면 큰 값. 그리퍼 패드만 빼고 (grip_friction).
//   shortcut: friction 없이 restitution · contact_time 같은 칸만 적은 고정 물건 위에서는 코드의 마찰이 큰 값으로 이기고 튐도 섞인다, 그런 물건이 생기면 형상 짝으로 바꾼다
//   나머지 SurfacePhysics 칸은 그 물건 ↔ 바닥 (평면) 의 값이다: 물건끼리 · 벽과의 접촉은 바뀌지 않는다
struct ObjectPhysics : SurfacePhysics {
  std::optional<double> mass;           // kg
  std::optional<double> grip_friction;  // 물건 ↔ 그리퍼 패드의 미끄럼 마찰
  std::optional<double> grip_stiffness;  // N/m, 물건 ↔ 그리퍼 패드: 닿는 점 하나가 1 m 파일 때의 힘. 없으면 가벼운 물건일수록 깊이 파인다

  bool operator==(const ObjectPhysics&) const = default;
};

// 범위 밖이면 std::invalid_argument. where: 어느 것의 물성인가 (오류에)
void check(const SurfacePhysics& surface, const std::string& where);
void check(const ObjectPhysics& object, const std::string& where);

// over 에 적힌 칸은 over 의 것, 나머지는 base 의 것 (코드 ← 월드 파일 ← 물성 파일)
SurfacePhysics merged(const SurfacePhysics& base, const SurfacePhysics& over);
ObjectPhysics merged(const ObjectPhysics& base, const ObjectPhysics& over);

}  // namespace srf_simulator
