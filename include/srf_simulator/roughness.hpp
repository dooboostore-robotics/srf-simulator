#pragma once
// 재질마다 거칠기 (0 매끈 ~ 1 거칠다) 한 벌: 그림 옆에 _rough 맵이 없는 표면 (색만 · 인쇄한 그림 · 로봇) 이 쓴다. 같은 재질은 여기 값 하나.
//   근거: 같은 재질의 실측 맵 (data/textures/*_rough, ambientCG) 의 평균. 맵이 없는 재질은 옆에 까닭을 적는다.
//   맵이 있는 그림에는 주지 않는다 (숫자가 맵을 덮는다) — 그림을 바탕으로만 빌려 쓴 유리 · 화면은 예외
namespace srf_simulator::roughness {

inline constexpr double kGlass = 0.05;     // 유리 · 아크릴 · 투명 PET · 꺼진 화면: 맵 없음 — 연마면이라 가장 매끈한 맵 (metal_2 0.03) 근처
inline constexpr double kMetal = 0.27;     // metal_3 0.27 (알루미늄 캔 · 테)
inline constexpr double kPlastic = 0.36;   // plastic · plastic_4 0.36 (코팅한 종이팩 · 비닐 라벨 · 로봇 겉판도)
inline constexpr double kScreen = 0.40;    // 켜진 화면 (눈부심 방지 필름): plastic_1 · plastic_3 0.40
inline constexpr double kPaint = 0.52;     // plaster_wall (칠한 벽) 0.52
inline constexpr double kConcrete = 0.56;  // concrete_1 · 2 · 3 의 평균
inline constexpr double kRubber = 0.59;    // rubber 0.59
inline constexpr double kPaper = 0.63;     // paper 0.63 (AprilTag 도: 반사가 있으면 검출이 흔들린다)
inline constexpr double kSoil = 0.67;      // soil 0.67
inline constexpr double kFabric = 0.67;    // fabric_1 · fabric_2 0.67 (열기구 천)
inline constexpr double kWood = 0.67;      // wood 0.67
inline constexpr double kLeaf = 0.68;      // leaves 0.68

}  // namespace srf_simulator::roughness
