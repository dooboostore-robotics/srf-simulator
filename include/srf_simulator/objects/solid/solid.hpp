#pragma once
// 사무실 오브젝트의 공통 바탕: 상자 · 원기둥 부품을 여럿 묶은 물체 (의자 = 앉는 판 + 등받이 + 기둥 + 받침 …).
//   mass == 0 이면 월드 지형 (is_static: 벽 · 바닥 · 천장 · 기둥 · 창 — 움직이지 않고 화면에서도 집지 않는다),
//   아니면 free joint 로 떠 있는 실제 무게의 물체 (가구 · 소품 — 부딪히면 밀리고, 화면에서 집어 옮기거나 돌릴 수 있다).
//   첫 tick 에 MuJoCo 몸을 붙인다 (WafflePiArm 과 같은 방식). 화면용 모양은 visuals() 가 보고한다.
//   부품 하나가 collides = false 이면 부딪히지는 않지만 광선 (라이다 · 깊이 카메라) 에는 맞는다 (장식 · 천장 · 조명).
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_simulator/roughness.hpp"
#include "srf_simulator/world.hpp"
#include "srf_simulator/objects/solid/texture_path.hpp"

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
  double metallic = 0.0;  // 금속성 (RobotVisual::metallic): 맨 금속 (알루미늄 · 스테인리스 · 크롬 · 황동) 만 1. 칠한 쇠 · 녹 · 인쇄한 캔은 겉이 비금속이라 0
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
  Surface surface;              // 겉면 그림 · 광택 (색은 그림에 곱한다)
  double pitch = 0.0;           // yaw 다음 y 둘레로 기울임 (rad): π/2 면 원기둥 · 캡슐이 x 방향으로 눕는다. 가운데는 그대로 z0 + height/2
  std::shared_ptr<const srf_simulator::Mesh> mesh;  // shape == Mesh: 지역 좌표 그대로 (x, y, z0 만큼 옮겨 그린다)
  double emission = 0.0;        // 스스로 빛남 (조명판 · 화면 · 창)
  bool visible = true;          // false = 충돌 · 광선만 (메시 모양을 대신하는 단순한 충돌 모양)
  bool sensed = true;           // false = 화면에만 (물리 몸 · 라이다 · 깊이 광선 모두 없음 — 사용감 얼룩 · 긁힘처럼 얇은 겉모양)
  bool scan_mesh = false;       // shape == Mesh: 광선 (라이다) 도 이 메시에 맞는다 (부딪히지는 않는다). 이런 부품이 있는 물건의 보이지 않는 충돌 모양은 광선에서 빠진다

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

// 부품 만들기 도우미 (오브젝트 생성자에서 쓴다)
inline SolidPart box(double x, double y, double hx, double hy, double z0, double h, Color color, bool collides = true, double yaw = 0.0,
                     bool overhead = false) {
  return SolidPart{SolidShape::Box, x, y, hx, hy, z0, h, yaw, color, collides, overhead, Surface{}, 0.0, nullptr, 0.0, true, true};
}
inline SolidPart cyl(double x, double y, double r, double z0, double h, Color color, bool collides = true, bool overhead = false) {
  return SolidPart{SolidShape::Cylinder, x, y, r, 0.0, z0, h, 0.0, color, collides, overhead, Surface{}, 0.0, nullptr, 0.0, true, true};
}

// 구: 가운데 높이 zc
inline SolidPart sphere(double x, double y, double r, double zc, Color color, bool collides = true) {
  return SolidPart{SolidShape::Sphere, x, y, r, 0.0, zc - r, 2.0 * r, 0.0, color, collides, false, Surface{}, 0.0, nullptr, 0.0, true, true};
}
// 선 캡슐 (축 z): 바닥에서 z0, 끝에서 끝 length
inline SolidPart capsule(double x, double y, double r, double z0, double length, Color color, bool collides = true) {
  return SolidPart{SolidShape::Capsule, x, y, r, 0.0, z0, length, 0.0, color, collides, false, Surface{}, 0.0, nullptr, 0.0, true, true};
}
// 누운 원기둥 · 캡슐: 가운데 (x, y, zc), 길이 length, 방향 yaw (0 = x 축을 따라)
inline SolidPart lying(SolidShape shape, double x, double y, double zc, double r, double length, double yaw, Color color, bool collides = true) {
  SolidPart part{shape, x, y, r, 0.0, zc - length / 2.0, length, yaw, color, collides, false, Surface{}, 0.0, nullptr, 0.0, true, true};
  part.pitch = 1.5707963267948966;
  return part;
}

// 메시 부품 (화면에만): 지역 좌표의 메시를 (x, y, z) 로 옮기고 yaw 만큼 돌려 그린다
inline SolidPart mesh_part(std::shared_ptr<const srf_simulator::Mesh> mesh, double x, double y, double z, Color color, double yaw = 0.0) {
  SolidPart part{SolidShape::Mesh, x, y, 0.0, 0.0, z, 0.0, yaw, color, false, false, Surface{}, 0.0, nullptr, 0.0, true, true};
  part.mesh = std::move(mesh);
  return part;
}
// 그림 한 장을 그대로 붙이는 판 (화면 · 표지 · 자판): 지역 x = 0 평면에서 +x 를 본다, 폭 w (y 방향) · 높이 h (z 방향), 가운데가 원점.
//   그림 좌표 0..1 (그림 왼쪽 = −y, 그림 위 = +z) — Surface 의 크기를 1 로 주면 그림이 판에 딱 한 장
std::shared_ptr<const srf_simulator::Mesh> image_quad(double w, double h);
// 같은 판을 nx × ny 칸으로 나눈 것 (그림 좌표 같음) — 찌그러뜨리거나 (crumple) 눌린 자국을 낼 수 있다 (종이팩 · 골판지 면)
std::shared_ptr<const srf_simulator::Mesh> image_grid(double w, double h, int nx, int ny);
// 위 (+z) 를 보는 원판 (지역 z = 0, 가운데가 원점): 위에서 본 사진 한 장을 붙인다 — 그림 가운데가 원판 가운데,
//   원판 가장자리가 그림 가운데에서 image_radius (그림 폭 비율, 0.5 = 그림 가장자리) 만큼 떨어진 곳 (캔 뚜껑 · 병뚜껑 윗면)
std::shared_ptr<const srf_simulator::Mesh> image_disc(double radius, double image_radius, int segments = 48);
// 메시에 위 (z) 에서 내려다본 사진 한 장을 비춘다 (그림 좌표를 x · y 로 다시 매긴다): 가운데 = 그림 가운데, radius = 그림 가장자리 (캔 바닥 돔처럼 굽은 면)
std::shared_ptr<const srf_simulator::Mesh> planar_uv(const srf_simulator::Mesh& mesh, double radius);
// 위 (up) 또는 아래를 보는 판 (지역 z = 0, 가운데가 원점): x 길이 along_x · y 길이 along_y, 그림 한 장이 판에 꽉 차게 —
//   그림 세로 = x (그림 위 = +x), 그림 가로 = y — 보는 쪽 (위 · 아래) 에서 그림이 뒤집히지 않는다 (종이팩 윗면 · 밑면)
std::shared_ptr<const srf_simulator::Mesh> image_flat(double along_x, double along_y, bool up);

// 보이지 않는 충돌 모양 (메시 물체의 몸 대신)
inline SolidPart hidden(SolidPart part) {
  part.visible = false;
  return part;
}

// 바닥과 만나는 자리의 접촉 그림자 (부드럽게 번지는 어두운 자국 — 이게 없으면 물체가 바닥에 오려 붙인 듯 떠 보인다)
//   Footprint: 바닥에 닿는 부품들의 발자국 둘레로 둥글게 (가구 · 기둥) · Edge: 길이 방향 양옆 띠 (벽) · None: 바닥 · 천장 · 바닥 위 얇은 것
enum class ContactShadow { Footprint, Edge, None };

class Solid : public srf_simulator::WorldObject {
 public:
  Solid(std::vector<SolidPart> parts, double solid_mass);
  // 부품 하나짜리: Box: a = 반폭 x, b = 반폭 y. Cylinder: a = 반지름 (b 는 안 쓴다). height = 바닥에서 윗면까지
  Solid(SolidShape shape, double a, double b, double solid_height, double solid_mass, std::array<double, 3> solid_color);

  void tick(double time, double dt) override;
  void visuals(std::vector<srf_simulator::RobotVisual>& out) const override;
  void lights(std::vector<srf_simulator::Light>& out) const override;
  // 화면에서 집어 옮기기 · 돌리기: 떠 있는 물체는 물리 몸을, 고정 물체는 형상 자리를 함께 옮긴다
  void move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) override;

 protected:
  // 빛을 낸다 (오브젝트 기준 자리 x · y · z): 조명 · 스탠드
  void emit_light(double x, double y, double z, Color color, double intensity, double range);
  ContactShadow contact_shadow_ = ContactShadow::Footprint;

 private:
  void attach(srf_simulator::Physics& physics);

  std::vector<SolidPart> parts_;
  std::vector<srf_simulator::Light> lights_;  // 오브젝트 기준 자리
  std::vector<std::pair<std::string, std::size_t>> static_geoms_;  // 고정 물체: 형상 이름 · 부품 번호 (옮길 때 다시 놓는다)
  [[nodiscard]] std::pair<std::array<double, 3>, std::array<double, 4>> static_pose(const SolidPart& part) const;
  bool attached_ = false;
};

}  // namespace srf_simulator
