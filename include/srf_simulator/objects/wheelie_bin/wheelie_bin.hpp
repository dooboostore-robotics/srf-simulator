#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 바퀴 달린 수거함: 아래로 좁아지는 플라스틱 통 · 테두리 · 앞 (−y) 의 라벨 · 옆 손잡이 · 캐스터 넷. 뚜껑은 따로 (Piece::Lid) 뒤 테두리의 경첩에 단다. 원점 = 바닥 가운데, 뚜껑은 경첩.
//   그림은 data/textures/label_<label>.png. 색은 라벨을 따른다 (플라스틱 파랑 · 유리 초록 · 종이 갈색 · 캔 노랑 · 일반 회색). seed 로 바랜 색 · 자국이 다르다
class WheelieBin final : public Solid {
 public:
  enum class Piece { Body, Lid };
  explicit WheelieBin(const std::string& label = "plastic", double width = 1.1, double depth = 0.95, double height = 1.15, Piece piece = Piece::Body, unsigned seed = 0);
  [[nodiscard]] std::string kind() const override { return "wheelie_bin"; }

 private:
  static std::vector<SolidPart> make_parts(const std::string& label, double width, double depth, double height, Piece piece, unsigned seed);
};

}  // namespace srf_simulator
