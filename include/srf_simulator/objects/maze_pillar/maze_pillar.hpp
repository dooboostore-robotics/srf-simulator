#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 아크릴 미로의 기둥 (고정, 한 변 size 의 사각 기둥, 판보다 5 mm 높다):
//   Connector = 판과 판을 잇는 파란 3D 프린트 연결 기둥 (나사 박힌 플라스틱) — 판 둘 이상이 만나는 곳
//   Profile   = 판 하나만 닿는 끝의 알루미늄 프로파일 (각 면 가운데 T 홈)
//   seed: 색 (프린트 · 알루미늄 결) · 연결 기둥의 나사 자리
class MazePillar final : public Solid {
 public:
  enum class Kind { Connector, Profile };
  explicit MazePillar(Kind kind = Kind::Connector, double size = 0.04, double pillar_height = 0.305, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "maze_pillar"; }

  static std::vector<SolidPart> make_parts(Kind kind, double size, double pillar_height, unsigned seed);
};

}  // namespace srf_simulator
