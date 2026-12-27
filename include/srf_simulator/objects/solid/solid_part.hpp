#pragma once
// 물건을 이루는 값: 부품 · 겉면 · 빛 · 접촉 그림자 (물리 엔진을 모른다)
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator {

// Box: a · b = 반폭 x · y, height = 높이 · Cylinder: a = 반지름, height = 높이 · Sphere: a = 반지름 (height = 2a) · Capsule: a = 반지름, height = 끝에서 끝 길이
using Color = std::array<double, 3>;

enum class SolidShape { Box, Cylinder, Sphere, Capsule, Mesh };  // Mesh: 화면에만 (충돌은 다른 부품이 맡는다)

// 표면: 그림 (srf-simulator data/textures/ 의 이름, 확장자 없이 = .jpg, 투명이 있는 그림은 .png 까지) · 그림 한 장이 덮는 크기 (m) · 광택 (RobotVisual::gloss) · 불투명도.
//   그림이 없으면 색만
struct Surface {
  std::string texture;
  double size = 1.0;
  double gloss = 0.0;
  double opacity = 1.0;  // 1 미만 또는 그림의 알파 → 뒤가 비친다
  double contrast = 1.0;  // 그림 대비 (1 = 원본, 0.7 = 평균 둘레로 0.7 배 — 실기 카메라 영상에 맞춘 흐림). 같은 (그림, 대비) 는 한 벌만 만든다
  std::optional<double> roughness = std::nullopt;  // 거칠기 0 ~ 1 (RobotVisual::roughness): 비우면 그림 옆의 _rough 맵. 맵이 없는 표면은 roughness.hpp 의 재질 값을 준다
  std::optional<double> metallic = std::nullopt;  // 금속성 (RobotVisual::metallic): 비우면 그림 옆의 _metallic 맵. 맨 금속 (알루미늄 · 스테인리스 · 크롬 · 황동) 만 1. 칠한 쇠 · 녹 · 인쇄한 캔은 겉이 비금속이라 0
};

struct SolidPart {
  SolidShape shape = SolidShape::Box;
  double x = 0.0, y = 0.0;      // 오브젝트 중심 (바닥 위 발자국 가운데) 에서 본 부품 자리 (m)
  double a = 0.1, b = 0.1;      // Box: 반폭 x · y.  Cylinder: a = 반지름
  double z0 = 0.0, height = 0.1;  // 바닥에서 부품 아랫면까지 · 부품 높이
  double yaw = 0.0;             // 오브젝트 기준 부품 방향 (rad)
  std::array<double, 3> color{0.7, 0.7, 0.7};
  bool collides = true;         // false = 부딪히지 않는다 (광선에는 맞는다)
  bool overhead = false;        // 천장 (카메라가 위에서 내려다보면 숨긴다)
  Surface surface = {};              // 겉면 그림 · 광택 (색은 그림에 곱한다)
  double pitch = 0.0;           // yaw 다음 y 둘레로 기울임 (rad): π/2 면 원기둥 · 캡슐이 x 방향으로 눕는다. 가운데는 그대로 z0 + height/2
  std::shared_ptr<const srf_simulator::Mesh> mesh = nullptr;  // shape == Mesh: 지역 좌표 그대로 (x, y, z0 만큼 옮겨 그린다)
  double emission = 0.0;        // 스스로 빛남 (조명판 · 화면 · 창)
  bool visible = true;          // false = 충돌 · 광선만 (메시 모양을 대신하는 단순한 충돌 모양)
  bool sensed = true;           // false = 화면에만 (물리 몸 · 라이다 · 깊이 광선 모두 없음 — 사용감 얼룩 · 긁힘처럼 얇은 겉모양)
  bool scan_mesh = false;       // shape == Mesh: 광선 (라이다) 도 이 메시에 맞는다 (부딪히지는 않는다). 이런 부품이 있는 물건의 보이지 않는 충돌 모양은 광선에서 빠진다
  std::string mesh_file = {};    // mesh 를 읽은 파일 (비면 코드가 만든 메시: 저장할 때 OBJ 로 쓴다)
  double scale = 1.0;            // 크기 배율 (파일의 scale). a · b · height · mesh 는 이미 곱한 값이다. Mesh 면 그 파일의 길이 단위 → m
  double density = 1.0;          // 물건의 무게를 부품에 나눌 때 부피에 곱한다 (쇠 받침은 속 빈 갓보다 무겁다)

  // 표면을 입힌 사본: box(...).with({"parquet", 1.2})
  [[nodiscard]] SolidPart with(Surface s) const {
    SolidPart copy = *this;
    copy.surface = std::move(s);
    return copy;
  }
  // 거칠기를 준 사본 (_rough 맵이 없는 표면): cyl(...).rough(roughness::kSoil)
  [[nodiscard]] SolidPart rough(double value) const {
    SolidPart copy = *this;
    copy.surface.roughness = value;
    return copy;
  }
  // 맨 금속인 사본: box(...).with({"brushed_metal", 0.4, 0.7}).metal()
  [[nodiscard]] SolidPart metal() const {
    SolidPart copy = *this;
    copy.surface.metallic = 1.0;
    return copy;
  }
};

// 바닥과 만나는 자리의 접촉 그림자 (부드럽게 번지는 어두운 자국 — 이게 없으면 물체가 바닥에 오려 붙인 듯 떠 보인다)
//   Footprint: 바닥에 닿는 부품들의 발자국 둘레로 둥글게 (가구 · 기둥) · Edge: 길이 방향 양옆 띠 (벽) · None: 바닥 · 천장 · 바닥 위 얇은 것
enum class ContactShadow { Footprint, Edge, None };

// 점광원 (천장 조명 · 스탠드 …): 그리는 쪽 (GPU) 이 이 빛으로 면을 비춘다. 물리 · 센서와는 상관없다
struct Light {
  srf_engine::msgs::Vector3 position;
  std::array<double, 3> color{1.0, 0.95, 0.88};
  double intensity = 1.0;  // 1 m 거리에서의 밝기 (상대 값)
  double range = 6.0;      // 이 거리 밖은 빛이 닿지 않는다 (m)
};

}  // namespace srf_simulator
