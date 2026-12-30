#pragma once
// 사무실 오브젝트의 공통 바탕: 상자 · 원기둥 부품을 여럿 묶은 물체 (의자 = 앉는 판 + 등받이 + 기둥 + 받침 …).
//   mass == 0 이면 월드 지형 (is_static: 벽 · 바닥 · 천장 · 기둥 · 창 — 움직이지 않고 화면에서도 집지 않는다),
//   아니면 free joint 로 떠 있는 실제 무게의 물체 (가구 · 소품 — 부딪히면 밀리고, 화면에서 집어 옮기거나 돌릴 수 있다).
//   첫 tick 에 MuJoCo 몸을 붙인다 (WafflePiArm 과 같은 방식). 화면용 모양은 visuals() 가 보고한다.
//   부품 하나가 collides = false 이면 부딪히지는 않지만 광선 (라이다 · 깊이 카메라) 에는 맞는다 (장식 · 천장 · 조명).
#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_simulator/roughness.hpp"
#include "srf_simulator/world.hpp"
#include "srf_simulator/objects/solid/limp_body.hpp"
#include "srf_simulator/objects/solid/soft_shell.hpp"
#include "srf_simulator/objects/solid/texture_path.hpp"

namespace srf_simulator {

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

// 두 점을 잇는 보이지 않는 충돌 캡슐 (스탠드 팔 · 줄기). yaw = 물건의 z 축 둘레로 통째로 돌린다
SolidPart hidden_rod(const Vec3f& from, const Vec3f& to, double radius, Color color, double yaw = 0.0);

class Solid : public srf_simulator::WorldObject {
 public:
  Solid(std::vector<SolidPart> parts, double solid_mass);
  // config.objects (안의 물건들) 는 보지 않는다: World 가 하나씩 부모와 함께 만든다
  explicit Solid(const ObjectConfig& config, Solid* parent = nullptr);
  void adopt(const ObjectConfig& config, Solid* parent);  // 이름 · 무게 · 물성 · 자리를 설정에서 받는다. 월드에 넣기 전에 한 번
  std::uint32_t seed = 0;                                 // one_of 에서 고를 때 쓴 수 (World 가 적는다)
  [[nodiscard]] const ObjectPose& placed() const { return config_->pose; }  // 설정에 적힌 자리 (설정에서 만든 물건만)
  void put(const ObjectPose& at);                         // 그 자리로 (부모가 있으면 부모 기준)
  // 도는 중에 (시뮬레이션 스레드). true = 모양 · body_type 이 바뀌어 다음 걸음에 물리 모델을 다시 만든다. 물성 · 자리는 도는 모델에 바로 쓴다 (false)
  bool apply(const ObjectConfig& config);
  // 지금 값. 처음 자리에서 1 mm · 0.001 rad 안이면 처음 자리 그대로 (바닥에 앉으며 움직인 만큼은 옮긴 것이 아니다). 파일로 못 적는 물건이면 std::runtime_error
  [[nodiscard]] virtual ObjectConfig config() const;
  [[nodiscard]] std::string kind() const override;  // 설정에서 만든 것: 물건 파일의 이름
  void detach(srf_simulator::Physics& physics) override;
  [[nodiscard]] Solid* parent() const { return parent_; }
  [[nodiscard]] const std::vector<Solid*>& children() const { return children_; }
  void leave_parent();
  [[nodiscard]] srf_engine::msgs::Transform frame() const;  // 지금의 월드 자리
  // 부품 하나짜리: Box: a = 반폭 x, b = 반폭 y. Cylinder: a = 반지름 (b 는 안 쓴다). height = 바닥에서 윗면까지
  Solid(SolidShape shape, double a, double b, double solid_height, double solid_mass, std::array<double, 3> solid_color);

  void tick(double time, double dt) override;
  void sync(const srf_simulator::Physics& physics) override;
  [[nodiscard]] const SoftShell* soft_shell() const { return shell_.get(); }  // 눌리는 물건이 아니면 nullptr
  [[nodiscard]] const LimpBody* limp_body() const { return limp_.get(); }     // 접히는 물건이 아니면 nullptr
  [[nodiscard]] bool pierced(const std::array<double, 3>& from, const std::array<double, 3>& to) const;  // 이 선 (월드) 이 접히는 물건의 겉을 지나나
  void visuals(std::vector<srf_simulator::RobotVisual>& out) const override;
  void lights(std::vector<srf_simulator::Light>& out) const override;
  // 화면에서 집어 옮기기 · 돌리기: 떠 있는 물체는 물리 몸을, 고정 물체는 형상 자리를 함께 옮긴다
  void move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) override;
  // 물성. 비운 칸은 월드의 바닥 (World::ground_physics), 그것도 비었으면 코드의 값이다. 도는 중에 바꾸면 다음 걸음부터 듣는다 (시뮬레이션 스레드에서 부른다).
  //   고정 물건은 표면의 칸만 받고 (닿는 모든 것과의 값), mass · grip_friction 은 std::invalid_argument
  [[nodiscard]] const ObjectPhysics& object_physics() const { return object_physics_; }
  void set_object_physics(const ObjectPhysics& object);
  void apply_physics() override;

 protected:
  [[nodiscard]] bool from_file() const { return config_.has_value(); }
  [[nodiscard]] double base_z() const { return base_z_; }
  [[nodiscard]] double kept_after(const Press& press) const;  // 남는 변위 (m). 보통: yield 를 넘은 만큼, 펴도 residue 만큼
  [[nodiscard]] std::shared_ptr<const Mesh> dented(const SolidPart& part) const;  // 그릴 모양. 보통: 껍질을 따라 휜 메시
  // 빛을 낸다 (오브젝트 기준 자리 x · y · z): 조명 · 스탠드
  void emit_light(double x, double y, double z, Color color, double intensity, double range);
  ContactShadow contact_shadow_ = ContactShadow::Footprint;

 private:
  void attach(srf_simulator::Physics& physics);
  void place(const ObjectPose& at);
  void loosen(srf_simulator::Physics& physics, double time);  // 접히는 물건: 손이 가까우면 관절을 달고, 떠나면 굳힌다
  void set_shape(const ObjectConfig& config);
  [[nodiscard]] bool jointed() const { return config_ && config_->joint && !is_static; }  // 부모 몸 아래의 몸이다 (고정 부모에 붙인 것은 그냥 고정)
  [[nodiscard]] srf_engine::msgs::Transform target() const;  // 설정대로면 있을 월드 자리
  void follow(const srf_engine::msgs::Transform& before);    // 부모가 before 에서 지금 자리로 옮겨졌다
  void set_joint(const JointConfig& joint);                  // 감쇠 · 마찰 · 위치를 도는 모델에

  [[nodiscard]] bool fastened() const { return config_ && config_->joint && is_static; }  // 고정 부모에 fixed 로 붙었다
  [[nodiscard]] Solid* anchor();       // fixed 로 이어진 고정 물건들의 뿌리: 이들은 한 몸이다
  [[nodiscard]] bool bears() const;    // 그 묶음에 관절로 붙은 것이 있다

  // mover.cpp
  void follow_path(const PathConfig& path, double dt);
  void swing(const JointConfig& joint, double time, double dt);  // joint 의 walk · animation
  void animate(double time, double dt);
  std::optional<AnimationConfig::Moment> moment(double time);  // animation 의 지금
  void run_belt(const BeltConfig& belt, double time, double dt);
  void send_back(double speed, double time);
  [[nodiscard]] std::shared_ptr<const Mesh> belt_now(const SolidPart& part) const;  // 그림이 지금만큼 밀린 벨트
  void belt_seam(std::vector<srf_simulator::RobotVisual>& out) const;
  [[nodiscard]] std::array<double, 2> belt_size() const;  // 길이 · 폭: 부딪히는 상자
  double walked_ = 0.0, stride_ = 0.0;
  std::optional<double> swing_;                                         // 지난 걸음까지 간 거리, 걷는 정도 0 – 1, 지난 걸음의 각
  double carried_ = 0.0;                                                // 벨트가 지금까지 간 거리
  std::map<std::string, double> touched_at_;                            // 벨트 위의 물건이 로봇에 마지막으로 닿은 시각 (s)
  mutable std::vector<std::shared_ptr<const Mesh>> turns_;              // 그림이 조금씩 밀린 같은 벨트
  [[nodiscard]] bool stiff() const;                     // 나나 내 위의 물건이 articulated: false 다

  std::optional<srf_engine::msgs::Pose2D> on_path_;  // 길 위의 자리 (없음 = 지금 놓인 자리에서 시작)
  std::array<double, 5> extent_{};                   // 놓인 모양의 앞뒤 (x) · 옆 (y) · 높이: x0 x1 y0 y1 z1
  std::size_t next_point_ = 0;
  double waited_ = 0.0, travelled_ = 0.0;
  bool arrived_ = false;
  std::optional<double> animated_since_;                         // 움직이기 시작한 시각
  std::optional<srf_engine::msgs::Transform> animated_;          // 지난 걸음의 자리
  double round_ = 0.0;                                           // 지난 걸음의 바퀴
  std::array<double, 6> rate_{};                                 // 지난 걸음의 빠르기
  const Solid* waits_for_ = nullptr;  // 지금 이것이 앞에 있어 서 있다

  Solid* parent_ = nullptr;
  std::vector<Solid*> children_;
  mjsBody* holder_ = nullptr;  // 내 몸. 고정 물건은 관절로 붙은 자식이 있을 때만 (자식이 내 모양과 부딪히지 않게 뺄 짝의 이름)
  mjsJoint* joint_ = nullptr;
  std::optional<ObjectConfig> config_;  // 설정에서 만든 물건

  double base_z_ = 0.0;                 // 고정 물건의 밑면 높이 (설정에서)
  std::vector<mjsGeom*> all_geoms_;     // 광선만 맞는 것까지

  std::vector<SolidPart> parts_;
  std::unique_ptr<SoftShell> shell_;
  std::vector<std::shared_ptr<const Mesh>> bent_;  // 부품마다의 눌린 모양 (비면 안 눌렸다)
  std::array<double, 16> bent_for_{};
  std::unique_ptr<LimpBody> limp_;
  double hand_at_ = -1.0;  // s, 손이 마지막으로 가까이 있던 때
  ObjectPhysics object_physics_;
  std::optional<double> code_mass_;  // 물성이 무게를 바꾸기 전의 값
  std::vector<mjsGeom*> geoms_;      // 부딪히는 형상 (물리에 붙은 뒤)
  std::vector<srf_simulator::Light> lights_;  // 오브젝트 기준 자리
  std::vector<std::pair<std::string, std::size_t>> static_geoms_;  // 고정 물체: 형상 이름 · 부품 번호 (옮길 때 다시 놓는다)
  [[nodiscard]] std::pair<std::array<double, 3>, std::array<double, 4>> static_pose(const SolidPart& part) const;
  bool attached_ = false;
  bool surface_set_ = false;  // 고정 물건의 표면 값을 바꾼 적이 있다 (비우면 되돌려야 한다)
};

}  // namespace srf_simulator
