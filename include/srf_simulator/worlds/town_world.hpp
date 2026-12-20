#pragma once
#include "srf_simulator/world.hpp"

namespace srf_simulator::worlds {

// 마을 12 × 12 m (가운데 원점, 위 = 북): 네거리 (폭 1.5 m 길 둘 · 노란 점선 · 건널목), 박공지붕 집 넷, 빌딩 셋 (3.5 · 5 · 6 m 짜리 창 무늬),
//   낮은 상가, 옥상 물탱크, 가로등 넷, 둘레 생울타리 (40 cm), 드럼통 · 상자 둘, 네거리 위에 떠 있는 열기구.
//   물리 (MuJoCo) 를 켠다 — 집 · 빌딩 · 울타리 · 상자 · 가로등 · 물탱크 · 드럼통은 부딪힌다, 열기구 · 바닥 그림 · 의자 는 부딪히지 않는다.
class TownWorld final : public World {
 public:
  TownWorld();
  // 열기구 (화면에서 옮긴다 — 자리 · 높이)
  [[nodiscard]] WorldObject* balloon() const { return balloon_; }

 private:
  WorldObject* balloon_ = nullptr;
};

// 같은 마을을 이미 있는 월드에 채운다 (물리 켬 · 열기구의 객체를 돌려준다). 이 ws 의 MultiControlWorld 가 이것을 쓴다
WorldObject* add_town(World& world);

}  // namespace srf_simulator::worlds
