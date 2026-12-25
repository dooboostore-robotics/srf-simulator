#pragma once
#include <map>
#include <array>

#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 벨트 컨베이어의 틀 (고정): 옆 레일 · 다리 · 양끝 드럼 · 받침 롤러 · 옆 가드 · 모터 · 비상 정지 단추. 길이가 x 방향, height = 벨트 윗면. 길이 · 폭이 0 이면 seed 가 고른다 (벨트도 같은 seed 면 같은 크기). seed 로 색 · 다리 · 가드 · 모터 쪽이 다르다. 벨트는 따로 (ConveyorBelt)
class Conveyor final : public Solid {
 public:
  explicit Conveyor(double length = 0.0, double width = 0.0, double height = 0.86, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "conveyor"; }

 private:
  static std::vector<SolidPart> make_parts(double length, double width, double height, unsigned seed);
};

// 도는 벨트: 위에 놓인 것을 마찰로 나른다. 윗면은 제자리에 있고 빠르기만 있는 판이다 (걸음마다 관절을 되돌린다) — 파일에서 x 방향 prismatic 관절로 틀에 단다. 원점 = 윗면 가운데
//   recycle: 끝까지 간 물건을 처음 자리로 되돌린다 (순간 이동이다: 빈 벨트가 되지 않게 하는 연출). 로봇이 닿아 있는 것 · 처음 자리가 막힌 것은 그대로 둔다
class ConveyorBelt final : public Solid {
 public:
  explicit ConveyorBelt(double length = 0.0, double width = 0.0, double belt_speed = 0.35, bool recycle = false, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "conveyor_belt"; }
  void tick(double time, double dt) override;
  void visuals(std::vector<RobotVisual>& out) const override;

  double speed;  // m/s, +x 쪽. 0 = 선다. 도는 중에 바꿔도 된다 (시뮬레이션 스레드에서)

 private:
  ConveyorBelt(std::array<double, 2> size, double belt_speed, bool recycle);
  void send_back(double time);
  double length_, width_, travel_ = 0.0;
  bool recycle_;
  std::map<std::string, double> touched_at_;  // 로봇에 마지막으로 닿은 시각 (s)
  std::vector<std::shared_ptr<const Mesh>> turns_;  // 그림이 조금씩 밀린 같은 벨트
};

}  // namespace srf_simulator
