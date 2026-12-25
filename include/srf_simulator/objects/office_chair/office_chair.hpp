#pragma once
#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

// 사무 의자 (사진의 주황 · 검정 메시 의자): 5발 받침 (휜 다리 + 바퀴) · 가스 실린더 · 둥근 쿠션 · 요추 곡선 등받이 (아래 검정 · 위 주황) · 팔걸이. 앞이 +x. seed 로 높이 · 기울기 · 색 · 팔걸이가 조금씩 다르다
class OfficeChair final : public Solid {
 public:
  // 파일의 의자는 조각을 관절로 잇는다: 받침 + 도는 앉는 판 + 캐스터 (목 + 바퀴) 다섯. Whole = 한 덩어리 (코드로 만드는 월드)
  enum class Piece { Whole, Base, Seat, Caster, Wheel };
  explicit OfficeChair(double seat_height = 0.45, unsigned seed = 0, Piece piece = Piece::Whole);
  [[nodiscard]] std::string kind() const override { return "office_chair"; }

 private:
  static std::vector<SolidPart> make_parts(double seat_height, unsigned seed, Piece piece);
};

}  // namespace srf_simulator
