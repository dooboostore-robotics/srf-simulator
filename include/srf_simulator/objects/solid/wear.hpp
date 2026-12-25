#pragma once
// 사용감: 같은 물건 (같은 부품 구조) 이라도 seed 마다 모양이 조금씩 다르다 — 찌그러짐 · 이 빠진 모서리 · 긁힘 · 얼룩 · 바랜 자리.
//   모든 기본 물건이 생성자에서 worn(make_parts(…), seed, Wear::…) 로 부품에 덧붙인다 (같은 seed 면 늘 같은 자국).
//   덧붙이는 조각은 모두 불투명 (센서 · 진실 화면에서 같은 그림): 바랜 자리는 같은 그림을 조금 밝게 · 어둡게 칠한 판,
//   얼룩은 어두운 조각 몇 개, 이 빠짐은 모서리에 박힌 짙은 작은 조각, 찌그러짐은 메시 부품을 seed 로 흔든 것
#include <vector>

#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

struct Wear {
  double scuffs = 0.0;  // 면 1 m² 당 바랜 · 손때 묻은 자리 수 (같은 그림을 ± 10 % 밝기로)
  double stains = 0.0;  // 면 1 m² 당 어두운 얼룩 수 (쏟은 것 · 물 자국 · 먼지)
  double chips = 0.0;   // 윗모서리 1 m 당 이 빠진 · 칠 벗겨진 · 찢긴 자리 수
  double dents = 0.0;   // 메시 부품 찌그러뜨림 (m, 0 = 그대로)
  double size = 0.04;   // 얼룩 · 바랜 자리의 크기 (m)
  double dent_frequency = 8.0;  // 찌그러짐 물결 (1 m 에 몇 번 — 작은 물건일수록 크게)
  double fade = 0.12;           // 바랜 자리 밝기 차 (± 비율)
  double grime = 0.3;           // 얼룩이 어두운 정도 (0 = 없음, 0.3 = 30 % 어둡게)

  // 쓰임새마다 정한 값 (사무실 · 분리수거 물건)
  static Wear furniture() { return {6.0, 1.5, 3.0, 0.0008, 0.05}; }      // 책상 · 의자 · 서랍장 · 선반
  static Wear architecture() { return {0.8, 0.3, 0.6, 0.0, 0.12}; }      // 벽 · 기둥 · 천장 · 바닥 · 창
  static Wear metal() { return {4.0, 0.6, 1.5, 0.0015, 0.04}; }          // 드럼통 · 철망 · 금속 판
  static Wear plastic() { return {5.0, 1.0, 1.0, 0.0008, 0.04}; }        // 플라스틱 · 전자기기
  // 아크릴 판: 같은 판 그림 위의 옅은 손자국 · 먼지 얼룩만 (이 빠짐 · 찌그러짐 없음)
  static Wear acrylic() { return {3.0, 1.5, 0.0, 0.0, 0.06, 8.0, 0.05, 0.08}; }
  static Wear soft() { return {3.0, 2.0, 0.0, 0.003, 0.05, 12.0}; }            // 천 · 화분 · 식물
  static Wear item() { return {150.0, 60.0, 60.0, 0.0, 0.012}; }        // 손에 쥐는 작은 물건 (캔 · 병 · 우유팩 — 찌그러짐은 물건이 실제 접히는 모양으로 낸다)
  static Wear cardboard() { return {40.0, 20.0, 25.0, 0.0, 0.03}; }      // 골판지 상자 (눌린 면은 CardboardBox 가 면마다 낸다)
};

// parts 에 seed 의 사용감을 덧붙인 것. 상자 부품의 옆면 · 윗면 (2 cm 넘는 것), 메시 부품 (찌그러짐) 만 손댄다 — 기울인 부품 · 보이지 않는 충돌 부품은 그대로
std::vector<SolidPart> worn(std::vector<SolidPart> parts, unsigned seed, const Wear& wear);

// 상표가 찍힌 겉면 (캔 · 병 · 종이팩의 실물 사진) 을 상표 없는 우리 그림으로 바꾼 것: 셋 가운데 seed 가 고른다. 모양은 그대로
std::vector<SolidPart> unbranded(std::vector<SolidPart> parts, unsigned seed);

}  // namespace srf_simulator
